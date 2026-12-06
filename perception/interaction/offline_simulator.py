from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from perception.pipeline.board_geometry import homographies, transform_points
from perception.pipeline.corner_refinement import refine_board_corners
from perception.robot.mock_robot import (
    MockRobot,
    MockRobotConfig,
    RobotExecutionState,
)
from perception.supervisor import (
    MockScene,
    SupervisorConfig,
    SupervisorFSM,
    SupervisorState,
)

from .models import PhysicalObject, SquareObject
from .targeting import build_scene_objects


def _best_board(result, minimum_confidence: float) -> np.ndarray | None:
    if result.keypoints is None or result.boxes is None or len(result.boxes) == 0:
        return None
    confidences = result.boxes.conf.detach().cpu().numpy()
    index = int(np.argmax(confidences))
    if float(confidences[index]) < minimum_confidence:
        return None
    corners = result.keypoints.xy[index].detach().cpu().numpy().astype(np.float32)
    return corners if corners.shape == (4, 2) else None


def _pieces(result, minimum_confidence: float) -> tuple[list[np.ndarray], list[float]]:
    if result.masks is None or result.boxes is None:
        return [], []
    polygons: list[np.ndarray] = []
    kept_confidences: list[float] = []
    confidences = result.boxes.conf.detach().cpu().numpy()
    for polygon, confidence in zip(result.masks.xy, confidences):
        if float(confidence) >= minimum_confidence and len(polygon) >= 3:
            polygons.append(np.asarray(polygon, dtype=np.float32))
            kept_confidences.append(float(confidence))
    return polygons, kept_confidences


def _resolve_image(args: argparse.Namespace) -> Path:
    if args.image is not None:
        return args.image
    image_dir = args.dataset / "piece" / "images" / args.split
    images = sorted(image_dir.glob("*.jpg")) + sorted(image_dir.glob("*.png"))
    if not images:
        raise FileNotFoundError(f"No test images found in {image_dir}")
    if args.index < 0 or args.index >= len(images):
        raise IndexError(f"--index must be between 0 and {len(images) - 1}")
    return images[args.index]


def _infer_scene(
    image: np.ndarray,
    piece_weights: Path,
    board_weights: Path,
    confidence: float,
    device: str,
    piece_imgsz: int,
    board_imgsz: int,
    refine_corners: bool,
) -> tuple[np.ndarray, list[PhysicalObject], dict[str, SquareObject], bool]:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError(
            "Install requirements-perception.txt before running Phase 2"
        ) from exc

    board_result = YOLO(str(board_weights)).predict(
        image, verbose=False, device=device, imgsz=board_imgsz
    )[0]
    piece_result = YOLO(str(piece_weights)).predict(
        image, verbose=False, device=device, imgsz=piece_imgsz
    )[0]

    corners = _best_board(board_result, confidence)
    if corners is None:
        raise RuntimeError("Board detection failed. Try another image or lower --confidence.")
    refined = False
    if refine_corners:
        precise_corners = refine_board_corners(image, corners)
        if precise_corners is not None:
            corners = precise_corners
            refined = True

    polygons, confidences = _pieces(piece_result, confidence)
    if not polygons:
        raise RuntimeError("No pieces detected. Try another image or lower --confidence.")
    physical, squares = build_scene_objects(polygons, corners, confidences)
    return corners, physical, squares, refined


def _draw_scene(
    image: np.ndarray,
    physical_objects: list[PhysicalObject],
    squares: dict[str, SquareObject],
    supervisor: SupervisorFSM,
    board_to_image: np.ndarray,
    gaze_xy: tuple[int, int] | None,
    hand_xy: tuple[int, int] | None,
    pointer_xy: tuple[int, int] | None,
    message: str,
) -> np.ndarray:
    machine = supervisor.selection
    robot = supervisor.robot
    height, width = image.shape[:2]
    panel_height = 142
    canvas = np.full((height + panel_height, width, 3), 25, dtype=np.uint8)
    canvas[:height] = image

    for square in squares.values():
        color = (70, 70, 70) if square.selectable else (50, 70, 170)
        thickness = 1
        if machine.destination and square.square_id == machine.destination.square_id:
            color, thickness = (0, 210, 255), 3
        cv2.polylines(
            canvas,
            [np.rint(square.image_polygon).astype(np.int32)],
            True,
            color,
            thickness,
            cv2.LINE_AA,
        )

    for physical in physical_objects:
        selected = machine.source and physical.object_id == machine.source.object_id
        color = (0, 220, 255) if selected else (255, 220, 0)
        cv2.polylines(
            canvas,
            [np.rint(physical.polygon).astype(np.int32)],
            True,
            color,
            3 if selected else 2,
            cv2.LINE_AA,
        )
        center = tuple(np.rint(physical.image_center).astype(int))
        cv2.putText(
            canvas,
            physical.object_id,
            (center[0] + 4, center[1] - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            color,
            1,
            cv2.LINE_AA,
        )

    if pointer_xy is not None:
        cv2.circle(canvas, pointer_xy, 3, (230, 230, 230), -1, cv2.LINE_AA)
    if gaze_xy is not None:
        cv2.circle(canvas, gaze_xy, 10, (70, 240, 70), 2, cv2.LINE_AA)
        cv2.line(
            canvas,
            (gaze_xy[0] - 13, gaze_xy[1]),
            (gaze_xy[0] + 13, gaze_xy[1]),
            (70, 240, 70),
            1,
            cv2.LINE_AA,
        )
    if hand_xy is not None:
        cv2.drawMarker(
            canvas,
            hand_xy,
            (255, 90, 230),
            cv2.MARKER_DIAMOND,
            20,
            2,
            cv2.LINE_AA,
        )

    robot_status = robot.status()
    if robot_status.state != RobotExecutionState.IDLE:
        robot_image_xy = transform_points(
            np.float32([[robot_status.pose.x, robot_status.pose.y]]), board_to_image
        )[0]
        robot_xy = tuple(np.rint(robot_image_xy).astype(int))
        cv2.circle(canvas, robot_xy, 13, (255, 150, 40), 3, cv2.LINE_AA)
        cv2.putText(
            canvas,
            f"robot z={robot_status.pose.z:.2f}",
            (robot_xy[0] + 8, robot_xy[1] - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (255, 190, 80),
            1,
            cv2.LINE_AA,
        )
        if robot_status.holding_object:
            cv2.circle(canvas, robot_xy, 6, (40, 40, 240), -1, cv2.LINE_AA)

    status = machine.last_status
    source = status.source_object_id or "-"
    destination = status.destination_square_id or "-"
    cv2.putText(
        canvas,
        f"SUPERVISOR: {supervisor.state.value}  INTERACTION: {status.state.value}  "
        f"source={source} destination={destination}",
        (8, height + 23),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (245, 245, 245),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        "Left:gaze Right:hand E:execute C:cancel V:verify-fail F:robot-fail X:E-stop R:recover",
        (8, height + 48),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        (210, 210, 210),
        1,
        cv2.LINE_AA,
    )
    target_text = (
        f"gaze={status.gaze_target or '-'} hand={status.hand_target or '-'} "
        f"candidate={status.candidate_target or '-'} agreement={status.agreement_ratio:.0%}"
    )
    cv2.putText(
        canvas,
        target_text,
        (8, height + 73),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        (210, 210, 210),
        1,
        cv2.LINE_AA,
    )
    robot_text = (
        f"ROBOT: {robot_status.state.value}  progress={robot_status.progress:.0%} "
        f"gripper={'HOLDING' if robot_status.holding_object else 'OPEN'}"
    )
    cv2.putText(
        canvas,
        robot_text,
        (8, height + 96),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        (255, 190, 80),
        1,
        cv2.LINE_AA,
    )
    bar_left, bar_top, bar_right = 8, height + 106, max(9, width - 8)
    cv2.rectangle(canvas, (bar_left, bar_top), (bar_right, bar_top + 10), (75, 75, 75), 1)
    active_progress = robot_status.progress if robot.active else status.dwell_progress
    progress_right = bar_left + int((bar_right - bar_left) * active_progress)
    cv2.rectangle(
        canvas,
        (bar_left, bar_top),
        (progress_right, bar_top + 10),
        (60, 210, 255),
        -1,
    )
    if message:
        cv2.putText(
            canvas,
            message,
            (8, height + 137),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (80, 220, 255),
            1,
            cv2.LINE_AA,
        )
    return canvas


def run(args: argparse.Namespace) -> None:
    image_path = _resolve_image(args)
    image = cv2.imread(str(image_path))
    if image is None:
        raise FileNotFoundError(f"Unable to read image: {image_path}")

    corners, physical, squares, refined = _infer_scene(
        image=image,
        piece_weights=args.piece_weights,
        board_weights=args.board_weights,
        confidence=args.confidence,
        device=args.device,
        piece_imgsz=args.piece_imgsz,
        board_imgsz=args.board_imgsz,
        refine_corners=args.refine_corners,
    )
    _, board_to_image = homographies(corners)
    robot = MockRobot(MockRobotConfig(time_scale=args.mock_time_scale))
    supervisor = SupervisorFSM(
        MockScene(physical, squares),
        robot=robot,
        config=SupervisorConfig(
            dwell_seconds=args.dwell,
            minimum_agreement_ratio=args.agreement_ratio,
            source_hit_margin_px=args.source_margin,
            arm_clear_seconds=args.arm_clear_seconds,
            verification_required_frames=args.verification_frames,
            verification_max_frames=args.verification_max_frames,
        ),
    )

    cursor: dict[str, tuple[int, int] | None] = {
        "pointer": None,
        "gaze": None,
        "hand": None,
    }

    def on_mouse(event: int, x: int, y: int, flags: int, userdata: object) -> None:
        del flags, userdata
        if y >= image.shape[0]:
            return
        cursor["pointer"] = (x, y)
        if event == cv2.EVENT_LBUTTONDOWN:
            cursor["gaze"] = (x, y)
        elif event == cv2.EVENT_RBUTTONDOWN:
            cursor["hand"] = (x, y)

    window = "Phase 2 - Offline Gaze-Hand Simulator"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, on_mouse)
    supervisor.message = (
        f"Loaded {image_path.name}: {len(physical)} pieces, refinement="
        f"{'yes' if refined else 'fallback'}"
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.robot_log.parent.mkdir(parents=True, exist_ok=True)
    args.supervisor_log.parent.mkdir(parents=True, exist_ok=True)
    last_robot_state = robot.state
    last_supervisor_state = supervisor.state

    def append_jsonl(path: Path, payload: dict) -> None:
        with path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(payload, ensure_ascii=False) + "\n")

    def log_supervisor_status(status) -> None:
        append_jsonl(
            args.supervisor_log,
            {
                "command_id": status.command_id,
                "supervisor_state": status.state.value,
                "interaction_state": status.interaction_state.value,
                "robot_state": status.robot.state.value,
                "scene_version": status.scene_version,
                "verification_samples": status.verification_samples,
                "verification_consecutive": status.verification_consecutive,
                "timestamp": time.time(),
                "message": status.message,
                "error": status.error,
            },
        )

    while True:
        now = time.monotonic()
        status = supervisor.update(cursor["gaze"], cursor["hand"], now)
        robot_status = status.robot
        if robot_status.state != last_robot_state:
            append_jsonl(
                args.robot_log,
                {
                    "command_id": robot_status.command_id,
                    "state": robot_status.state.value,
                    "pose_board_xyz": [
                        robot_status.pose.x,
                        robot_status.pose.y,
                        robot_status.pose.z,
                    ],
                    "holding_object": robot_status.holding_object,
                    "timestamp": time.time(),
                    "error": robot_status.error,
                },
            )
            last_robot_state = robot_status.state
        if status.state != last_supervisor_state:
            log_supervisor_status(status)
            last_supervisor_state = status.state
        canvas = _draw_scene(
            image,
            supervisor.scene.physical_objects,
            supervisor.scene.square_objects,
            supervisor,
            board_to_image,
            cursor["gaze"],
            cursor["hand"],
            cursor["pointer"],
            status.message,
        )
        cv2.imshow(window, canvas)
        key = cv2.waitKey(16) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("c"):
            supervisor.cancel(time.monotonic())
            if supervisor.state in {SupervisorState.READY, SupervisorState.COMPLETE}:
                cursor["gaze"] = None
                cursor["hand"] = None
        elif key in (ord("e"), 13):
            command = supervisor.request_execute(time.monotonic())
            if command is None:
                supervisor.message = "Select and lock source and destination first."
            else:
                append_jsonl(args.output, command.to_dict())
                precheck_status = supervisor.status(time.monotonic())
                log_supervisor_status(precheck_status)
                last_supervisor_state = precheck_status.state
        elif key == ord("f"):
            if not supervisor.inject_robot_failure(
                "failure injected from keyboard", time.monotonic()
            ):
                supervisor.message = "Robot failure can only be injected while executing."
        elif key == ord("v"):
            if not supervisor.force_next_verification_failure():
                supervisor.message = "Verification failure cannot be armed in this state."
        elif key == ord("x"):
            supervisor.emergency_stop(time.monotonic())
        elif key == ord("r"):
            if supervisor.state == SupervisorState.E_STOP:
                supervisor.reset_emergency_stop(scene_confirmed_safe=True)
            elif supervisor.state in {SupervisorState.RECOVERY, SupervisorState.FAULT}:
                supervisor.manual_recovery_complete(object_returned_to_source=True)
            else:
                supervisor.message = "R is only available in RECOVERY, FAULT, or E_STOP."

    cv2.destroyAllWindows()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Phase 2 offline gaze-hand pick-and-place interaction simulator"
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="Input image")
    source.add_argument("--dataset", type=Path, help="Generated Phase 1 dataset root")
    parser.add_argument("--split", default="test", choices=("train", "val", "test"))
    parser.add_argument("--index", type=int, default=0, help="Image index in the split")
    parser.add_argument("--piece-weights", type=Path, required=True)
    parser.add_argument("--board-weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("results/phase2/commands.jsonl"))
    parser.add_argument("--confidence", type=float, default=0.5)
    parser.add_argument("--device", default="0")
    parser.add_argument("--piece-imgsz", type=int, default=640)
    parser.add_argument("--board-imgsz", type=int, default=640)
    parser.add_argument("--dwell", type=float, default=0.6)
    parser.add_argument("--agreement-ratio", type=float, default=0.8)
    parser.add_argument("--source-margin", type=float, default=8.0)
    parser.add_argument(
        "--mock-time-scale",
        type=float,
        default=1.0,
        help="Scale mock robot step durations (0.5 is twice as fast)",
    )
    parser.add_argument(
        "--robot-log",
        type=Path,
        default=Path("results/phase2/mock_robot_events.jsonl"),
    )
    parser.add_argument(
        "--supervisor-log",
        type=Path,
        default=Path("results/phase2/supervisor_events.jsonl"),
    )
    parser.add_argument("--arm-clear-seconds", type=float, default=0.3)
    parser.add_argument("--verification-frames", type=int, default=4)
    parser.add_argument("--verification-max-frames", type=int, default=5)
    parser.add_argument(
        "--refine-corners",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Use OpenCV 7x7 checkerboard refinement (default: enabled)",
    )
    return parser.parse_args()


def main() -> None:
    run(parse_args())


if __name__ == "__main__":
    main()