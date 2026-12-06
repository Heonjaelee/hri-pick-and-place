// GestureClassifier.cs  (어댑터)
//
// 이 클래스는 더 이상 제스처를 분류하지 않는다.
// 분류는 ISDK(ShapeRecognizerActiveState)가, 명령 확정은 GestureCommandRouter가 한다.
// 이 파일은 QuestSender / TrackingDebugPanel 등 기존 public API에 의존하는 코드가
// 깨지지 않도록 유지하는 얇은 어댑터일 뿐이다.
//
// 클래스명이 실제 역할과 어긋나는 것은 인지된 기술 부채다.
// ISDK 파이프라인이 온디바이스에서 검증된 후 QuestSender가 GestureCommandRouter를
// 직접 구독하도록 바꾸고 이 파일을 제거한다.

using UnityEngine;

[DisallowMultipleComponent]
public class GestureClassifier : MonoBehaviour
{
    [Header("Source (필수)")]
    [Tooltip("씬의 GestureCommandRouter. 실제 제스처 판정은 전부 여기서 온다.")]
    public GestureCommandRouter router;

    [Header("Hand (트래킹 상태 보고용)")]
    public OVRHand hand;
    [Tooltip("더 이상 판정에 쓰이지 않는다. 인스펙터 참조 유지를 위해 남겨둔 필드.")]
    public OVRSkeleton skeleton;

    [Header("레거시 제스처 문자열")]
    [Tooltip("수신 측(PC/로봇)이 파싱하는 문자열과 반드시 일치해야 한다. " +
             "함부로 바꾸면 통신 프로토콜이 깨진다.")]
    public string nameNone = "None";
    public string nameStop = "Open_Palm";
    public string nameGrasp = "Closed_Fist";
    public string nameMove = "Pointing_Up";
    public string nameHome = "Pinch";
    public string nameRelease = "Victory";

    // ---- 기존 public API (변경 없음) ----
    public string CurrentGesture { get; private set; } = "None";
    public float CurrentConfidence { get; private set; }
    public bool IsHandTracked { get; private set; }
    public float HandTrackingConfidence { get; private set; }

    // 새 접근자 — 라우터의 원본 명령이 필요할 때
    public RobotCommand CurrentCommand => router != null ? router.Current : RobotCommand.Idle;
    public bool GateOpen => router != null && router.GateOpen;

    bool _warned;

    void Update()
    {
        IsHandTracked = hand != null && hand.IsTracked;

        HandTrackingConfidence = !IsHandTracked ? 0f
            : hand.HandConfidence == OVRHand.TrackingConfidence.High ? 1.0f : 0.5f;

        if (router == null)
        {
            if (!_warned)
            {
                _warned = true;
                Debug.LogError("[GestureClassifier] router 가 연결되지 않았습니다. " +
                               "씬의 GestureCommandRouter 를 인스펙터에서 연결하세요.", this);
            }
            CurrentGesture = nameNone;
            CurrentConfidence = 0f;
            return;
        }

        CurrentGesture = LegacyName(router.Current);

        // ISDK 포즈 판정은 boolean 이라 연속적인 신뢰도가 없다.
        // 유일하게 남은 등급 신호는 트래킹 신뢰도뿐이므로 그것을 그대로 쓴다.
        CurrentConfidence = router.Current == RobotCommand.Idle ? 0f : HandTrackingConfidence;
    }

    string LegacyName(RobotCommand c)
    {
        switch (c)
        {
            case RobotCommand.Stop: return nameStop;
            case RobotCommand.Grasp: return nameGrasp;
            case RobotCommand.Move: return nameMove;
            case RobotCommand.Home: return nameHome;
            case RobotCommand.Release: return nameRelease;
            default: return nameNone;
        }
    }
}
