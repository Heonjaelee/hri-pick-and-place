// DualCursorDwellController.cs
//
// 책임: head cursor / hand cursor 의 화면 좌표 계산, jitter smoothing,
//       alignment hysteresis, dwell 기반 화면 좌표 lock.
//
// 책임이 아닌 것 (Linux 담당):
//   - 제스처 label 해석, 로봇 명령 결정, YOLO 물체 판정, depth/좌표 변환, ABORT 결정
//
// 이 스크립트는 "화면 어디를 골랐는가"만 결정하고, 그 의미는 결정하지 않는다.

using System;
using UnityEngine;
using UnityEngine.UI;

[DisallowMultipleComponent]
public class DualCursorDwellController : MonoBehaviour
{
    public enum InteractionState
    {
        Aiming,       // 조준 중 (hand cursor 표시)
        LockPending,  // dwell 완료, Linux 응답 대기
        Locked,       // 선택 수락됨
        Rejected      // 선택 거부됨 / 응답 timeout
    }

    [Header("Tracking Sources")]
    public Transform headOrigin;              // Camera Rig/CenterEyeAnchor
    public OVRHand rightHand;
    public GestureStateCollector gestureStates;

    [Header("Interaction Surface")]
    public RectTransform videoScreen;         // Canvas/VideoScreenUI

    [Header("UI")]
    public RectTransform headCursor;          // 파란 CursorUI
    public RectTransform handCursor;          // 주황 HandCursorUI
    public RectTransform alignmentIndicator;
    public Image dwellProgress;

    [Header("Tracking validity")]
    [Tooltip("hand data가 high confidence가 아니면 tracking_valid=false 로 본다")]
    public bool requireHighConfidence = true;

    [Header("Smoothing / Alignment")]
    [Tooltip("EMA 시간상수(초). 프레임레이트와 무관하게 동작한다.")]
    public float smoothingTime = 0.08f;
    [Tooltip("alignment 진입 거리 (Canvas units)")]
    public float alignEnterDistance = 80f;
    [Tooltip("alignment 해제 거리 (Canvas units). enter보다 커야 hysteresis가 성립한다.")]
    public float alignExitDistance = 110f;
    [Tooltip("exit 거리를 넘은 상태가 이 시간 이상 지속돼야 alignment 취소")]
    public float alignExitGraceSeconds = 0.15f;

    [Header("Dwell / Selection")]
    public float dwellSeconds = 1.2f;
    [Tooltip("Linux 선택 응답 timeout(초). 0 이하이면 무한 대기.")]
    public float selectionResponseTimeout = 2f;
    [Tooltip("거부 표시 유지 시간(초)")]
    public float rejectedDisplaySeconds = 1f;

    [Header("Standalone (서버 없이 Quest 단독 테스트)")]
    public bool standaloneAutoAccept = false;
    public string standaloneMockLabel = "mock_target";
    [Tooltip("standalone에서 Locked 표시 후 Aiming으로 돌아가기까지의 시간(초)")]
    public float standaloneLockedHoldSeconds = 1.5f;

    [Header("Rendering")]
    public float surfaceOffset = 0.002f;
    public Color alignedColor = new Color(1f, 0.85f, 0.1f, 1f);    // 노랑
    public Color pendingColor = new Color(1f, 0.55f, 0.1f, 1f);    // 주황
    public Color acceptedColor = new Color(0.2f, 0.9f, 0.3f, 1f);  // 초록
    public Color rejectedColor = new Color(0.95f, 0.2f, 0.2f, 1f); // 빨강

    // ---- public 상태 ----
    public InteractionState State { get; private set; } = InteractionState.Aiming;

    public bool HeadTrackingValid { get; private set; }
    public bool HandTrackingValid { get; private set; }
    public bool PointerValid { get; private set; }
    public bool HeadOnVideo { get; private set; }
    public bool HandOnVideo { get; private set; }

    /// <summary>안전 정지 판단용. pointer/on-video 조건은 포함하지 않는다.</summary>
    public bool TrackingValid { get; private set; }

    /// <summary>선택 동작이 가능한가. tracking_valid와 별개다.</summary>
    public bool SelectionValid { get; private set; }

    public Vector2 HeadUv { get; private set; } = new Vector2(0.5f, 0.5f);
    public Vector2 HandUv { get; private set; } = new Vector2(0.5f, 0.5f);
    public Vector2 LockedUv { get; private set; } = new Vector2(0.5f, 0.5f);

    public bool IsAligned { get; private set; }

    /// <summary>Canvas units. 계산 불가하면 -1 (JSON에 NaN/Infinity를 넣지 않기 위함).</summary>
    public float AlignmentDistance { get; private set; } = -1f;

    public float DwellProgress { get; private set; }

    /// <summary>진행 중인 선택의 ID. 0 = 선택 없음.</summary>
    public int CurrentSelectionId { get; private set; }

    public string SelectedObjectLabel { get; private set; } = "";
    public string LastSelectionReason { get; private set; } = "";
    public string LastRobotState { get; private set; } = "";

    /// <summary>마지막 lock의 실제 dwell 시간(초).</summary>
    public float LastDwellSeconds { get; private set; }

    /// <summary>dwell 완료 시 1회만 발생한다.</summary>
    public event Action<int, Vector2> OnSelectionLocked;

    // ---- 내부 상태 ----
    SmoothedPoint _headSmooth;
    SmoothedPoint _handSmooth;

    bool _headPointValid;
    bool _handPointValid;

    float _dwellTimer;
    float _exitTimer;
    float _stateTimer;

    Vector2 _midpointAccum;
    float _midpointWeight;

    int _nextSelectionId;

    Graphic _indicatorGraphic;
    Color _indicatorColor;
    bool _indicatorColorSet;

    bool _warnedMissingRefs;

    struct SmoothedPoint
    {
        public Vector2 Value;
        public bool Valid;

        public void Feed(Vector2 raw, float dt, float smoothingTime)
        {
            if (!Valid)
            {
                // 화면 밖으로 나갔다가 다시 들어온 경우: 오래된 값을 재사용하지 않는다.
                Value = raw;
                Valid = true;
                return;
            }

            float alpha = smoothingTime <= 0f ? 1f : 1f - Mathf.Exp(-dt / smoothingTime);
            Value = Vector2.Lerp(Value, raw, Mathf.Clamp01(alpha));
        }

        public void Invalidate()
        {
            Valid = false;
        }
    }

    void Awake()
    {
        if (alignmentIndicator != null)
            _indicatorGraphic = alignmentIndicator.GetComponent<Graphic>();

        // 매 프레임이 아니라 초기화 시 1회만 정렬한다.
        BringToFront(headCursor);
        BringToFront(handCursor);
        BringToFront(alignmentIndicator);

        SetActive(handCursor, false);
        SetActive(headCursor, false);
        SetActive(alignmentIndicator, false);
        SetActive(dwellProgress != null ? dwellProgress.rectTransform : null, false);
    }

    void Update()
    {
        float dt = Mathf.Max(Time.deltaTime, 0f);

        WarnMissingRefsOnce();
        UpdateTrackingValidity();
        UpdateCursors(dt);
        UpdateSelectionValidity();

        if (!TrackingValid)
        {
            // 추적을 잃으면 진행 중인 alignment와 선택을 취소한다.
            if (IsAligned || State != InteractionState.Aiming)
                CancelSelection("tracking_lost");
        }
        else
        {
            switch (State)
            {
                case InteractionState.Aiming: UpdateAiming(dt); break;
                case InteractionState.LockPending: UpdateLockPending(dt); break;
                case InteractionState.Locked: UpdateLocked(dt); break;
                case InteractionState.Rejected: UpdateRejected(dt); break;
            }
        }

        ApplyVisuals();
    }

    // ------------------------------------------------------------------
    // tracking validity
    // ------------------------------------------------------------------

    void UpdateTrackingValidity()
    {
        HeadTrackingValid = headOrigin != null && headOrigin.gameObject.activeInHierarchy;

        bool handTracked = rightHand != null && rightHand.IsTracked;

        bool handConfident =
            handTracked &&
            (!requireHighConfidence ||
             (rightHand.IsDataHighConfidence &&
              rightHand.HandConfidence == OVRHand.TrackingConfidence.High));

        HandTrackingValid = handTracked && handConfident;

        // collector가 연결돼 있으면 그쪽 판정도 함께 만족해야 한다.
        if (gestureStates != null)
            HandTrackingValid = HandTrackingValid && gestureStates.HandTrackingValid;

        // PointerPose는 주먹 등 손 모양 변경 시 일시적으로 무효가 될 수 있다.
        // 이것은 tracking_valid=false 의 원인이 아니다 (안전 정지 트리거가 아님).
        PointerValid = handTracked && rightHand.IsPointerPoseValid;

        TrackingValid = HeadTrackingValid && HandTrackingValid;
    }

    void UpdateSelectionValidity()
    {
        SelectionValid = TrackingValid && PointerValid && HeadOnVideo && HandOnVideo;
    }

    // ------------------------------------------------------------------
    // cursors
    // ------------------------------------------------------------------

    void UpdateCursors(float dt)
    {
        bool headHit = false;
        bool headInside = false;
        Vector2 headLocal = Vector2.zero;

        if (HeadTrackingValid && headOrigin != null)
            headHit = TryProject(headOrigin, headOrigin.forward, out headLocal, out headInside);

        HeadOnVideo = headHit && headInside;

        if (HeadOnVideo)
        {
            _headSmooth.Feed(headLocal, dt, smoothingTime);
            _headPointValid = true;
            HeadUv = ToUv(_headSmooth.Value);
        }
        else
        {
            _headSmooth.Invalidate();
            _headPointValid = false;
        }

        // PointerPose는 프로퍼티 접근만으로 GameObject를 생성하므로
        // IsPointerPoseValid 가 true 일 때만 접근한다.
        bool handHit = false;
        bool handInside = false;
        Vector2 handLocal = Vector2.zero;

        if (HandTrackingValid && PointerValid)
        {
            Transform pointer = rightHand.PointerPose;
            if (pointer != null)
                handHit = TryProject(pointer, pointer.forward, out handLocal, out handInside);
        }

        HandOnVideo = handHit && handInside;

        if (HandOnVideo)
        {
            _handSmooth.Feed(handLocal, dt, smoothingTime);
            _handPointValid = true;
            HandUv = ToUv(_handSmooth.Value);
        }
        else
        {
            _handSmooth.Invalidate();
            _handPointValid = false;
        }

        AlignmentDistance = (_headPointValid && _handPointValid)
            ? Vector2.Distance(_headSmooth.Value, _handSmooth.Value)
            : -1f;
    }

    /// <summary>
    /// origin에서 direction 으로 videoScreen 평면에 투영한다.
    /// 평면에 맞으면 true, 그 중 rect 내부이면 inside=true.
    /// </summary>
    bool TryProject(Transform origin, Vector3 direction, out Vector2 localPoint, out bool inside)
    {
        localPoint = Vector2.zero;
        inside = false;

        if (origin == null || videoScreen == null)
            return false;

        Plane plane = new Plane(-videoScreen.forward, videoScreen.position);
        Ray ray = new Ray(origin.position, direction.normalized);

        if (!plane.Raycast(ray, out float distance) || distance <= 0f)
            return false;

        Vector3 local = videoScreen.InverseTransformPoint(ray.GetPoint(distance));

        if (float.IsNaN(local.x) || float.IsNaN(local.y) ||
            float.IsInfinity(local.x) || float.IsInfinity(local.y))
            return false;

        localPoint = new Vector2(local.x, local.y);
        inside = videoScreen.rect.Contains(localPoint);
        return true;
    }

    Vector2 ToUv(Vector2 localPoint)
    {
        if (videoScreen == null)
            return new Vector2(0.5f, 0.5f);

        Rect rect = videoScreen.rect;
        if (rect.width <= 0f || rect.height <= 0f)
            return new Vector2(0.5f, 0.5f);

        // 좌상단 (0,0), 우하단 (1,1)
        return new Vector2(
            Mathf.Clamp01(Mathf.InverseLerp(rect.xMin, rect.xMax, localPoint.x)),
            Mathf.Clamp01(1f - Mathf.InverseLerp(rect.yMin, rect.yMax, localPoint.y)));
    }

    // ------------------------------------------------------------------
    // states
    // ------------------------------------------------------------------

    void UpdateAiming(float dt)
    {
        bool distanceValid = AlignmentDistance >= 0f;

        if (!IsAligned)
        {
            if (distanceValid && AlignmentDistance <= alignEnterDistance)
                BeginAlignment();
            else
                return;
        }
        else
        {
            float exit = Mathf.Max(alignExitDistance, alignEnterDistance);

            if (!distanceValid || AlignmentDistance > exit)
            {
                _exitTimer += dt;
                if (_exitTimer >= alignExitGraceSeconds)
                {
                    CancelAlignment();
                    return;
                }
            }
            else
            {
                _exitTimer = 0f;
            }
        }

        // 짧은 jitter(허용 시간 이내) 동안에도 dwell은 유지된다.
        _dwellTimer += dt;

        // midpoint는 두 좌표가 모두 유효한 프레임에서만 시간 가중 누적한다.
        if (_headPointValid && _handPointValid && dt > 0f)
        {
            Vector2 midpoint = (_headSmooth.Value + _handSmooth.Value) * 0.5f;
            _midpointAccum += midpoint * dt;
            _midpointWeight += dt;
        }

        DwellProgress = dwellSeconds <= 0f ? 1f : Mathf.Clamp01(_dwellTimer / dwellSeconds);

        if (_dwellTimer >= dwellSeconds && _midpointWeight > 0f)
            CommitLock();
    }

    void BeginAlignment()
    {
        IsAligned = true;
        _exitTimer = 0f;
        _dwellTimer = 0f;
        _midpointAccum = Vector2.zero;
        _midpointWeight = 0f;
        DwellProgress = 0f;
    }

    void CancelAlignment()
    {
        IsAligned = false;
        _exitTimer = 0f;
        _dwellTimer = 0f;
        _midpointAccum = Vector2.zero;
        _midpointWeight = 0f;
        DwellProgress = 0f;
    }

    // dwell 완료. 하나의 dwell 에서 반드시 1회만 호출된다
    // (호출 즉시 State가 LockPending 으로 바뀌고 alignment가 리셋되기 때문).
    void CommitLock()
    {
        Vector2 averagedMidpoint = _midpointAccum / _midpointWeight;

        LockedUv = ToUv(averagedMidpoint);
        LastDwellSeconds = _dwellTimer;
        CurrentSelectionId = ++_nextSelectionId;
        SelectedObjectLabel = "";
        LastSelectionReason = "";

        CancelAlignment();
        DwellProgress = 1f;

        State = InteractionState.LockPending;
        _stateTimer = 0f;

        OnSelectionLocked?.Invoke(CurrentSelectionId, LockedUv);
    }

    void UpdateLockPending(float dt)
    {
        _stateTimer += dt;

        // 0 이하이면 timeout 없이 Linux 응답을 무한 대기한다.
        if (selectionResponseTimeout <= 0f || _stateTimer < selectionResponseTimeout)
            return;

        if (standaloneAutoAccept)
            ApplySelectionResult(CurrentSelectionId, true, standaloneMockLabel, "");
        else
            ApplySelectionResult(CurrentSelectionId, false, "", "selection_response_timeout");
    }

    void UpdateLocked(float dt)
    {
        _stateTimer += dt;

        // integrated 모드에서는 Linux의 robot_state 가 올 때까지 유지한다.
        if (standaloneAutoAccept && _stateTimer >= standaloneLockedHoldSeconds)
            ReturnToAiming();
    }

    void UpdateRejected(float dt)
    {
        _stateTimer += dt;

        if (_stateTimer >= rejectedDisplaySeconds)
            ReturnToAiming();
    }

    void ReturnToAiming()
    {
        State = InteractionState.Aiming;
        _stateTimer = 0f;
        CurrentSelectionId = 0;
        CancelAlignment();
    }

    void CancelSelection(string reason)
    {
        LastSelectionReason = reason;
        SelectedObjectLabel = "";
        State = InteractionState.Aiming;
        _stateTimer = 0f;
        CurrentSelectionId = 0;
        CancelAlignment();
    }

    // ------------------------------------------------------------------
    // Linux 응답 처리
    // ------------------------------------------------------------------

    /// <summary>
    /// Linux의 selection_result 적용. 현재 selection ID와 다른 오래된 응답은 무시한다.
    /// </summary>
    public void ApplySelectionResult(int selectionId, bool accepted, string objectLabel, string reason)
    {
        if (State != InteractionState.LockPending)
            return;

        if (CurrentSelectionId == 0 || selectionId != CurrentSelectionId)
            return;

        _stateTimer = 0f;

        if (accepted)
        {
            State = InteractionState.Locked;
            SelectedObjectLabel = objectLabel ?? "";
            LastSelectionReason = "";
        }
        else
        {
            State = InteractionState.Rejected;
            SelectedObjectLabel = "";
            LastSelectionReason = string.IsNullOrEmpty(reason) ? "rejected" : reason;
        }
    }

    /// <summary>Linux의 robot_state 적용. 종료 상태에서는 선택을 초기화한다.</summary>
    public void ApplyRobotState(string robotState)
    {
        LastRobotState = robotState ?? "";

        if (string.IsNullOrEmpty(LastRobotState))
            return;

        switch (LastRobotState.ToUpperInvariant())
        {
            case "DONE":
            case "ABORTED":
            case "ERROR":
            case "CANCELLED":
                SelectedObjectLabel = "";
                ReturnToAiming();
                break;
        }
    }

    // ------------------------------------------------------------------
    // visuals
    // ------------------------------------------------------------------

    void ApplyVisuals()
    {
        // head cursor: 화면과 교차할 때만 표시
        SetActive(headCursor, HeadOnVideo);
        if (HeadOnVideo)
            Place(headCursor, _headSmooth.Value);

        // hand cursor: Aiming 상태에서만 표시 (lock 직후 재등장 방지)
        bool showHand = State == InteractionState.Aiming && HandOnVideo;
        SetActive(handCursor, showHand);
        if (showHand)
            Place(handCursor, _handSmooth.Value);

        bool showIndicator =
            (State == InteractionState.Aiming && IsAligned) ||
            State == InteractionState.LockPending ||
            State == InteractionState.Locked ||
            State == InteractionState.Rejected;

        SetActive(alignmentIndicator, showIndicator);

        if (showIndicator)
        {
            Vector2 anchor;

            if (State == InteractionState.Aiming)
                anchor = (_headPointValid && _handPointValid)
                    ? (_headSmooth.Value + _handSmooth.Value) * 0.5f
                    : _headSmooth.Value;
            else
                anchor = FromUv(LockedUv);

            Place(alignmentIndicator, anchor);
            SetIndicatorColor(CurrentIndicatorColor());
        }

        bool showProgress = State == InteractionState.Aiming && IsAligned;
        SetActive(dwellProgress != null ? dwellProgress.rectTransform : null, showProgress);

        if (dwellProgress != null)
            dwellProgress.fillAmount =
                Mathf.Clamp01(State == InteractionState.Aiming ? DwellProgress : 1f);
    }

    Color CurrentIndicatorColor()
    {
        switch (State)
        {
            case InteractionState.LockPending: return pendingColor;
            case InteractionState.Locked: return acceptedColor;
            case InteractionState.Rejected: return rejectedColor;
            default: return alignedColor;
        }
    }

    void SetIndicatorColor(Color color)
    {
        if (_indicatorGraphic == null) return;
        if (_indicatorColorSet && _indicatorColor == color) return;

        _indicatorGraphic.color = color;
        _indicatorColor = color;
        _indicatorColorSet = true;
    }

    Vector2 FromUv(Vector2 uv)
    {
        if (videoScreen == null) return Vector2.zero;

        Rect rect = videoScreen.rect;
        return new Vector2(
            Mathf.Lerp(rect.xMin, rect.xMax, uv.x),
            Mathf.Lerp(rect.yMin, rect.yMax, 1f - uv.y));
    }

    void Place(RectTransform element, Vector2 localPoint)
    {
        if (element == null || videoScreen == null)
            return;

        Vector3 world = videoScreen.TransformPoint(new Vector3(localPoint.x, localPoint.y, 0f));
        element.position = world - videoScreen.forward * surfaceOffset;
    }

    static void BringToFront(RectTransform element)
    {
        if (element != null)
            element.SetAsLastSibling();
    }

    static void SetActive(RectTransform element, bool active)
    {
        if (element != null && element.gameObject.activeSelf != active)
            element.gameObject.SetActive(active);
    }

    void WarnMissingRefsOnce()
    {
        if (_warnedMissingRefs) return;
        if (headOrigin != null && rightHand != null && videoScreen != null) return;

        _warnedMissingRefs = true;
        Debug.LogError(
            "[DualCursorDwellController] 필수 참조 누락 " +
            $"(headOrigin={(headOrigin != null)}, rightHand={(rightHand != null)}, " +
            $"videoScreen={(videoScreen != null)}). tracking_valid 는 false 로 유지됩니다.", this);
    }
}
