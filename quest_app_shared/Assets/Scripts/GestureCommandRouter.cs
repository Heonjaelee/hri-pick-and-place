// GestureCommandRouter.cs
//
// Interaction SDK 의 포즈 인식 결과(IActiveState)를 로봇 명령으로 변환하는 얇은 어댑터.
// 포즈 인식 자체는 ISDK 가 전담한다. 이 스크립트가 추가로 책임지는 것은 세 가지뿐:
//
//   1) 상호 배타성  — 여러 포즈가 동시에 Active 가 되면 우선순위로 하나만 채택
//   2) 확정 지연    — holdTime 동안 유지돼야 명령 확정 (안전 명령은 별도 시간)
//   3) 신뢰도 게이팅 — 트래킹 신뢰도가 낮으면 명령을 내리지 않고 SafeCommand 로 폴백
//
// ISDK 의존 API 는 Oculus.Interaction.IActiveState.Active (bool) 하나뿐이라
// SDK 버전 변화에 잘 견딘다.
//
// 배선
//   1) 포즈별로 ISDK 문서대로 GameObject 구성:
//      ShapeRecognizerActiveState + TransformRecognizerActiveState + ActiveStateGroup
//   2) 그 ActiveStateGroup 을 아래 entries 의 activeState 에 드래그
//   3) command 에 대응 명령을 지정 (우선순위는 리스트 순서 = 위가 높음)

using System;
using System.Collections.Generic;
using UnityEngine;
using Oculus.Interaction;   // IActiveState

public enum RobotCommand
{
    Idle = 0,       // 아무 포즈도 확정되지 않음 (기본/폴백)
    Stop,           // 안전 정지
    Move,
    Grasp,
    Release,
    Home
}

public class GestureCommandRouter : MonoBehaviour
{
    [Serializable]
    public class Entry
    {
        [Tooltip("ISDK 의 ActiveStateGroup (또는 IActiveState 를 구현한 MonoBehaviour)")]
        public MonoBehaviour activeState;
        public RobotCommand command = RobotCommand.Idle;
        [Tooltip("이 명령만의 확정 지연. 0 이면 기본 holdTime 사용")]
        public float holdOverride = 0f;

        [NonSerialized] public IActiveState Cached;
    }

    [Header("Poses (위에 있을수록 우선순위 높음)")]
    public List<Entry> entries = new List<Entry>();

    [Header("Hand tracking gate")]
    public OVRHand hand;
    [Tooltip("HandConfidence 가 Low 이면 명령을 내리지 않는다")]
    public bool requireHighConfidence = true;
    [Tooltip("트래킹이 끊겼을 때 내보낼 명령. 안전 설계상 Stop 또는 Idle")]
    public RobotCommand safeCommand = RobotCommand.Stop;

    [Header("Timing")]
    [Tooltip("포즈가 이 시간 유지돼야 명령 확정")]
    public float holdTime = 0.15f;
    [Tooltip("아무 포즈도 없을 때 Idle 로 떨어지는 지연")]
    public float releaseTime = 0.05f;

    [Header("Debug")]
    public bool logChanges = true;

    public RobotCommand Current { get; private set; } = RobotCommand.Idle;
    public bool GateOpen { get; private set; }
    public string DebugText { get; private set; } = "";

    public event Action<RobotCommand> OnCommandChanged;

    RobotCommand _candidate = RobotCommand.Idle;
    float _timer;

    void Awake()
    {
        foreach (var e in entries)
        {
            if (e.activeState == null) continue;
            e.Cached = e.activeState as IActiveState;
            if (e.Cached == null)
                Debug.LogError($"[GestureCommandRouter] {e.activeState.name} 는 IActiveState 를 구현하지 않음", e.activeState);
        }
    }

    void Update()
    {
        float dt = Mathf.Max(Time.deltaTime, 1e-4f);

        GateOpen =
            hand != null && hand.IsTracked && hand.IsDataHighConfidence &&
            (!requireHighConfidence || hand.HandConfidence == OVRHand.TrackingConfidence.High);

        RobotCommand raw;
        float need;

        if (!GateOpen)
        {
            // 트래킹을 못 믿는 상태에서는 포즈 판정을 아예 신뢰하지 않는다.
            raw = safeCommand;
            need = releaseTime;
        }
        else
        {
            raw = RobotCommand.Idle;
            need = releaseTime;
            foreach (var e in entries)
            {
                if (e.Cached == null || !e.Cached.Active) continue;
                raw = e.command;                                    // 리스트 순서 = 우선순위
                need = e.holdOverride > 0f ? e.holdOverride : holdTime;
                break;
            }
        }

        if (raw != _candidate) { _candidate = raw; _timer = 0f; }
        else _timer += dt;

        if (_timer >= need && Current != _candidate)
        {
            Current = _candidate;
            if (logChanges) Debug.Log($"[GestureCommandRouter] -> {Current}");
            OnCommandChanged?.Invoke(Current);
        }

        BuildDebug(raw);
    }

    void BuildDebug(RobotCommand raw)
    {
        var sb = new System.Text.StringBuilder();
        sb.AppendLine(GateOpen ? "GATE OPEN" : $"GATE CLOSED -> {safeCommand}");
        sb.AppendLine($"conf {(hand != null ? hand.HandConfidence.ToString() : "no hand")}");
        foreach (var e in entries)
            sb.AppendLine($"  {(e.Cached != null && e.Cached.Active ? "[X]" : "[ ]")} " +
                          $"{(e.activeState != null ? e.activeState.name : "null")} -> {e.command}");
        sb.AppendLine($"raw {raw}  |  committed {Current}  ({_timer:0.00}s)");
        DebugText = sb.ToString();
    }
}
