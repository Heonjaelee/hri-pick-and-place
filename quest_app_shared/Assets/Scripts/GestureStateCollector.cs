// GestureStateCollector.cs
//
// ISDK(Interaction SDK)의 포즈 인식 결과(IActiveState)를 "있는 그대로" 수집만 한다.
//
// 이 스크립트가 하지 않는 것 (설계상 의도적으로 제외):
//   - ActiveState -> 로봇 명령(PICK/PLACE/HOME ...) 변환
//   - 우선순위 결정 / 상호 배타 처리
//   - 명령 확정 지연
//
// 여러 ActiveState가 동시에 true일 수 있다는 것을 전제로 하며,
// 해석은 전부 Linux 쪽이 담당한다. Unity는 label/active/duration만 보고한다.

using System;
using System.Collections.Generic;
using UnityEngine;
using Oculus.Interaction;   // IActiveState

[DisallowMultipleComponent]
public class GestureStateCollector : MonoBehaviour
{
    [Serializable]
    public class Entry
    {
        [Tooltip("Linux로 전송되는 라벨. 수신 측 파서와 문자열이 일치해야 한다.")]
        public string label = "";

        [Tooltip("ISDK의 ActiveStateGroup 등 IActiveState를 구현한 MonoBehaviour")]
        public MonoBehaviour activeState;

        [NonSerialized] public IActiveState Cached;
        [NonSerialized] public bool Active;
        [NonSerialized] public float ActiveSeconds;
        [NonSerialized] public bool ResolveFailed;
        [NonSerialized] public MonoBehaviour ResolvedFrom;
    }

    [Header("ActiveStates (비어 있어도 정상 동작)")]
    public List<Entry> entries = new List<Entry>();

    [Header("Hand tracking")]
    public OVRHand hand;

    [Tooltip("HandConfidence가 High가 아니면 hand tracking을 invalid로 본다")]
    public bool requireHighConfidence = true;

    /// <summary>OVRHand가 연결되어 있고 실제로 추적 중인가.</summary>
    public bool IsHandTracked { get; private set; }

    /// <summary>OVRHand.IsDataHighConfidence</summary>
    public bool IsHandDataHighConfidence { get; private set; }

    /// <summary>0.0 = 추적 없음, 0.5 = Low, 1.0 = High</summary>
    public float HandTrackingConfidence { get; private set; }

    /// <summary>
    /// 손 추적만을 기준으로 한 유효성. head 유효성은 포함하지 않는다.
    /// DualCursorDwellController가 head 유효성과 AND 하여 tracking_valid를 만든다.
    /// </summary>
    public bool HandTrackingValid { get; private set; }

    public int Count => entries != null ? entries.Count : 0;

    bool _warnedNoHand;

    void Awake()
    {
        ResolveAll();
    }

    void ResolveAll()
    {
        if (entries == null) return;

        for (int i = 0; i < entries.Count; i++)
            Resolve(entries[i], i);
    }

    // activeState가 런타임에 교체되는 경우도 있으므로 참조가 바뀌면 다시 캐시한다.
    // 실패한 참조는 ResolveFailed로 표시해 매 프레임 에러를 반복 출력하지 않는다.
    void Resolve(Entry e, int index)
    {
        if (e == null) return;

        if (e.ResolvedFrom == e.activeState && (e.Cached != null || e.ResolveFailed))
            return;

        e.ResolvedFrom = e.activeState;
        e.Cached = null;
        e.ResolveFailed = false;

        if (e.activeState == null)
            return;

        e.Cached = e.activeState as IActiveState;

        if (e.Cached == null)
        {
            e.ResolveFailed = true;
            Debug.LogError(
                $"[GestureStateCollector] entries[{index}] label=\"{Describe(e)}\" 에 연결된 " +
                $"'{e.activeState.GetType().Name}' ({e.activeState.name}) 는 " +
                "Oculus.Interaction.IActiveState 를 구현하지 않습니다. " +
                "ShapeRecognizerActiveState 또는 ActiveStateGroup 을 연결하세요.",
                e.activeState);
        }
    }

    void Update()
    {
        float dt = Mathf.Max(Time.deltaTime, 0f);

        UpdateHandState();

        if (entries == null) return;

        for (int i = 0; i < entries.Count; i++)
        {
            Entry e = entries[i];
            if (e == null) continue;

            Resolve(e, i);

            // 추적이 신뢰할 수 없으면 포즈 판정 자체를 신뢰하지 않는다.
            bool active = HandTrackingValid && e.Cached != null && e.Cached.Active;

            if (active)
            {
                e.ActiveSeconds = e.Active ? e.ActiveSeconds + dt : 0f;
                e.Active = true;
            }
            else
            {
                e.Active = false;
                e.ActiveSeconds = 0f;
            }
        }
    }

    void UpdateHandState()
    {
        if (hand == null)
        {
            if (!_warnedNoHand)
            {
                _warnedNoHand = true;
                Debug.LogWarning(
                    "[GestureStateCollector] hand(OVRHand)가 연결되지 않았습니다. " +
                    "hand tracking 유효성을 판단할 수 없어 항상 invalid로 보고합니다.", this);
            }

            IsHandTracked = false;
            IsHandDataHighConfidence = false;
            HandTrackingConfidence = 0f;
            HandTrackingValid = false;
            return;
        }

        IsHandTracked = hand.IsTracked;
        IsHandDataHighConfidence = hand.IsDataHighConfidence;

        HandTrackingConfidence = !IsHandTracked
            ? 0f
            : hand.HandConfidence == OVRHand.TrackingConfidence.High ? 1f : 0.5f;

        HandTrackingValid =
            IsHandTracked &&
            (!requireHighConfidence ||
             (IsHandDataHighConfidence && hand.HandConfidence == OVRHand.TrackingConfidence.High));
    }

    // ---- 조회 API (QuestSender / TrackingDebugPanel 용) ----

    public string GetLabel(int index)
    {
        Entry e = Get(index);
        return e == null ? "" : Describe(e);
    }

    public bool IsActive(int index)
    {
        Entry e = Get(index);
        return e != null && e.Active;
    }

    public float GetActiveSeconds(int index)
    {
        Entry e = Get(index);
        return e == null ? 0f : e.ActiveSeconds;
    }

    public bool IsEntryValid(int index)
    {
        Entry e = Get(index);
        return e != null && e.Cached != null;
    }

    /// <summary>현재 active인 label들을 buffer에 채운다. 동시에 여러 개가 나올 수 있다.</summary>
    public void GetActiveLabels(List<string> buffer)
    {
        if (buffer == null) return;
        buffer.Clear();
        if (entries == null) return;

        for (int i = 0; i < entries.Count; i++)
        {
            Entry e = entries[i];
            if (e != null && e.Active)
                buffer.Add(Describe(e));
        }
    }

    Entry Get(int index)
    {
        if (entries == null || index < 0 || index >= entries.Count)
            return null;
        return entries[index];
    }

    static string Describe(Entry e)
    {
        if (!string.IsNullOrEmpty(e.label)) return e.label;
        if (e.activeState != null) return e.activeState.name;
        return "unnamed";
    }
}
