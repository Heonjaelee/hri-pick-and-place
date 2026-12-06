// TrackingDebugPanel.cs
//
// 온디바이스 진단용 TMP 텍스트만 갱신한다. Console 로그는 출력하지 않는다.
// eye-gaze 기반 표시는 제거되었다 (커서 기반 상호작용으로 대체).

using System.Collections.Generic;
using System.Text;
using TMPro;
using UnityEngine;

[DisallowMultipleComponent]
public class TrackingDebugPanel : MonoBehaviour
{
    [Header("씬 참조")]
    public GestureStateCollector gestureStates;
    public DualCursorDwellController interaction;
    public QuestSender questSender;
    public VideoReceiver videoReceiver;
    public TMP_Text debugText;

    [Header("표시")]
    [Tooltip("갱신 주기(초). 0이면 매 프레임 갱신")]
    public float refreshInterval = 0.1f;
    [Tooltip("ActiveState 목록에 비활성 항목도 표시")]
    public bool showInactiveStates = true;

    readonly StringBuilder _sb = new StringBuilder(768);
    readonly List<string> _activeBuffer = new List<string>();
    float _timer;

    void Update()
    {
        if (debugText == null)
            return;

        _timer += Time.deltaTime;
        if (refreshInterval > 0f && _timer < refreshInterval)
            return;
        _timer = 0f;

        _sb.Length = 0;

        AppendTracking();
        AppendInteraction();
        AppendActiveStates();
        AppendSockets();

        debugText.text = _sb.ToString();
    }

    void AppendTracking()
    {
        if (interaction == null)
        {
            _sb.AppendLine("TRACKING: NO CONTROLLER");
            return;
        }

        _sb.AppendLine(interaction.TrackingValid ? "TRACKING VALID" : "TRACKING INVALID");
        _sb.AppendLine($"  head {(interaction.HeadTrackingValid ? "OK" : "LOST")}" +
                       $" / hand {(interaction.HandTrackingValid ? "OK" : "LOST")}" +
                       $" / pointer {(interaction.PointerValid ? "OK" : "INVALID")}");

        float confidence = gestureStates != null ? gestureStates.HandTrackingConfidence : 0f;
        _sb.AppendLine($"  hand conf {confidence:F2}" +
                       $" ({(gestureStates != null && gestureStates.IsHandDataHighConfidence ? "HIGH" : "LOW")})");

        _sb.AppendLine($"HEAD UV {interaction.HeadUv.x:F3}, {interaction.HeadUv.y:F3}" +
                       $"  on-video {(interaction.HeadOnVideo ? "YES" : "NO")}");
        _sb.AppendLine($"HAND UV {interaction.HandUv.x:F3}, {interaction.HandUv.y:F3}" +
                       $"  on-video {(interaction.HandOnVideo ? "YES" : "NO")}");
        _sb.AppendLine($"SELECTION VALID: {(interaction.SelectionValid ? "YES" : "NO")}");
    }

    void AppendInteraction()
    {
        if (interaction == null)
            return;

        _sb.AppendLine();

        string distance = interaction.AlignmentDistance < 0f
            ? "-"
            : interaction.AlignmentDistance.ToString("F1");

        _sb.AppendLine($"STATE: {interaction.State}" +
                       $"  aligned {(interaction.IsAligned ? "YES" : "NO")}");
        _sb.AppendLine($"ALIGN DIST: {distance}   DWELL: {interaction.DwellProgress:P0}");
        _sb.AppendLine($"SELECTION ID: {interaction.CurrentSelectionId}");
        _sb.AppendLine($"LOCKED UV: {interaction.LockedUv.x:F3}, {interaction.LockedUv.y:F3}");
        _sb.AppendLine($"OBJECT: {Or(interaction.SelectedObjectLabel, "-")}");
        _sb.AppendLine($"REASON: {Or(interaction.LastSelectionReason, "-")}");
        _sb.AppendLine($"ROBOT: {Or(interaction.LastRobotState, "-")}");
    }

    void AppendActiveStates()
    {
        _sb.AppendLine();

        if (gestureStates == null)
        {
            _sb.AppendLine("ACTIVE STATES: NO COLLECTOR");
            return;
        }

        int count = gestureStates.Count;
        if (count == 0)
        {
            _sb.AppendLine("ACTIVE STATES: (none registered)");
            return;
        }

        if (showInactiveStates)
        {
            _sb.AppendLine("ACTIVE STATES:");
            for (int i = 0; i < count; i++)
            {
                string mark = !gestureStates.IsEntryValid(i)
                    ? "[!]"
                    : gestureStates.IsActive(i) ? "[X]" : "[ ]";

                _sb.AppendLine($"  {mark} {gestureStates.GetLabel(i)} " +
                               $"{gestureStates.GetActiveSeconds(i):F2}s");
            }
            return;
        }

        gestureStates.GetActiveLabels(_activeBuffer);
        _sb.AppendLine($"ACTIVE STATES: {(_activeBuffer.Count == 0 ? "-" : string.Join(", ", _activeBuffer))}");
    }

    void AppendSockets()
    {
        _sb.AppendLine();

        string command = questSender == null
            ? "MISSING"
            : questSender.IsConnected ? "CONNECTED" : questSender.ConnectionStatus;

        string video = videoReceiver == null
            ? "MISSING"
            : videoReceiver.IsConnected
                ? (videoReceiver.HasReceivedFrame ? "STREAMING" : "CONNECTED")
                : "OFFLINE";

        _sb.AppendLine($"COMMAND: {command}");
        _sb.AppendLine($"VIDEO: {video}");

        if (questSender != null)
        {
            _sb.AppendLine($"SEQ: {questSender.LastSequence}");

            if (!string.IsNullOrEmpty(questSender.LastError))
                _sb.AppendLine($"SOCKET ERR: {Trim(questSender.LastError, 60)}");
        }
    }

    static string Or(string value, string fallback)
    {
        return string.IsNullOrEmpty(value) ? fallback : value;
    }

    static string Trim(string value, int max)
    {
        if (string.IsNullOrEmpty(value) || value.Length <= max)
            return value;
        return value.Substring(0, max) + "...";
    }
}
