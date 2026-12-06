// QuestSender.cs
//
// HMD -> Linux 명령 채널.
//   - 30Hz tracking heartbeat (tracking_valid 포함)
//   - dwell 완료 시 selection_lock 1회
//   - Linux의 selection_result / robot_state 수신
//
// HMD는 로봇 명령(RobotCommand)을 만들지 않는다. ABORT도 만들지 않는다.
// 통신 단절은 Linux의 heartbeat watchdog이 판단한다.
//
// WebSocket: 프로젝트에 이미 포함된 Meta.Net.NativeWebSocket 을 사용한다.
// 외부 com.endel.nativewebsocket 을 추가하면 Meta XR Voice 내부 복사본과
// GUID가 충돌하므로 절대 추가하지 않는다.
//
// 이 구현이 전제하는 Meta.Net.NativeWebSocket 의 동작 (실제 소스 확인 결과):
//   - DispatchMessageQueue() 가 없다. OnMessage 는 백그라운드 수신 스레드에서 직접 호출된다.
//     => 콜백에서는 큐에만 넣고 Unity API는 Update()에서만 만진다.
//   - Connect() 는 소켓이 닫힐 때까지 반환하지 않는다. => 재연결 루프의 자연스러운 대기점.
//   - SendText() 는 호출 스레드를 블로킹하며, 전송 중이면 내부 큐에 무제한 적재된다.
//     => 자체 큐 + 동시 전송 1개 제한으로 감싼다.

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using System.Threading.Tasks;
using UnityEngine;
using Meta.Net.NativeWebSocket;

[DisallowMultipleComponent]
public class QuestSender : MonoBehaviour
{
    [Header("연결 설정")]
    public string pcAddress = "ws://127.0.0.1:8766";
    public bool connectOnStart = false;
    [Tooltip("tracking heartbeat 전송 주기(Hz)")]
    public float sendRateHz = 30f;
    [Tooltip("연결이 끊긴 뒤 재연결까지 대기(초)")]
    public float reconnectDelaySeconds = 2f;

    [Header("씬 참조")]
    public DualCursorDwellController interaction;
    public GestureStateCollector gestureStates;

    [Header("손 관절 (평가용 기록, 2026-11-10)")]
    [Tooltip("양손 골격(OVRSkeleton) 관절 위치·회전과 머리 자세를 hand_joints 패킷으로 보낸다")]
    public bool sendHandJoints = true;
    [Tooltip("hand_joints 전송 주기(Hz)")]
    public float handJointRateHz = 30f;

    [Header("Debug")]
    public bool logEvents = true;
    [Tooltip("selection_lock 등 이벤트 패킷 큐 상한")]
    public int maxQueuedEventMessages = 16;

    // ---- public 상태 ----
    public bool IsConnected => SafeState() == WebSocketState.Open;
    public string ConnectionStatus { get; private set; } = "IDLE";
    public string LastError { get; private set; } = "";
    public int LastSequence { get; private set; }
    public int PendingEventCount => _eventQueue.Count;

    // ---- 내부 ----
    WebSocket _ws;
    bool _connectLoopRunning;
    bool _shouldRun;
    bool _quitting;

    Task _sendTask;
    string _pendingTracking;
    readonly Queue<string> _eventQueue = new Queue<string>();

    readonly ConcurrentQueue<string> _incoming = new ConcurrentQueue<string>();
    readonly ConcurrentQueue<string> _logQueue = new ConcurrentQueue<string>();
    readonly Queue<LocalResult> _localResults = new Queue<LocalResult>();

    readonly StringBuilder _sb = new StringBuilder(768);
    readonly List<string> _labelBuffer = new List<string>();

    float _sendTimer;
    float _handTimer;
    float _skeletonSearchTimer;
    string _pendingHands;
    OVRSkeleton _leftSkeleton;
    OVRSkeleton _rightSkeleton;
    int _sequence;
    bool _wasConnected;
    bool _subscribedToInteraction;
    DualCursorDwellController _subscribedInteraction;
    bool _warnedMissingRefs;
    bool _warnedBadMessage;

    struct LocalResult
    {
        public int SelectionId;
        public bool Accepted;
        public string Label;
        public string Reason;
    }

    // ------------------------------------------------------------------
    // lifecycle
    // ------------------------------------------------------------------

    void OnEnable()
    {
        SubscribeInteraction();
    }

    void OnDisable()
    {
        UnsubscribeInteraction();
    }

    void Start()
    {
        WarnMissingRefsOnce();

        if (connectOnStart)
            Connect();
        else
            ConnectionStatus = "IDLE (connectOnStart=false)";
    }

    // 중복 구독 방지: 이미 같은 대상에 구독돼 있으면 아무 것도 하지 않고,
    // 대상이 바뀌었으면 이전 구독을 먼저 해제한다.
    void SubscribeInteraction()
    {
        if (_subscribedToInteraction && _subscribedInteraction == interaction)
            return;

        UnsubscribeInteraction();

        if (interaction == null)
            return;

        interaction.OnSelectionLocked += HandleSelectionLocked;
        _subscribedInteraction = interaction;
        _subscribedToInteraction = true;
    }

    void UnsubscribeInteraction()
    {
        if (!_subscribedToInteraction)
            return;

        if (_subscribedInteraction != null)
            _subscribedInteraction.OnSelectionLocked -= HandleSelectionLocked;

        _subscribedInteraction = null;
        _subscribedToInteraction = false;
    }

    /// <summary>연결 시작. 이미 실행 중이면 무시한다 (중복 재연결 루프 방지).</summary>
    public void Connect()
    {
        if (_quitting || _connectLoopRunning)
            return;

        _shouldRun = true;
        _connectLoopRunning = true;
        RunConnectLoop();
    }

    /// <summary>연결 중지 및 재연결 중단.</summary>
    public void Disconnect()
    {
        _shouldRun = false;
        CloseSocket();
    }

    async void RunConnectLoop()
    {
        while (_shouldRun && !_quitting)
        {
            WebSocket socket = null;

            try
            {
                socket = new WebSocket(pcAddress);
            }
            catch (Exception e)
            {
                LastError = e.Message;
                ConnectionStatus = "BAD ADDRESS";
                _connectLoopRunning = false;
                return;   // 주소가 잘못된 경우 재시도해도 의미가 없다.
            }

            // 소켓마다 새 인스턴스이므로 이벤트 중복 구독이 발생하지 않는다.
            WebSocketOpenEventHandler onOpen = HandleOpen;
            WebSocketMessageEventHandler onMessage = HandleMessage;
            WebSocketErrorEventHandler onError = HandleError;
            WebSocketCloseEventHandler onClose = HandleClose;

            socket.OnOpen += onOpen;
            socket.OnMessage += onMessage;
            socket.OnError += onError;
            socket.OnClose += onClose;

            _ws = socket;
            ConnectionStatus = "CONNECTING";

            try
            {
                // Connect()는 소켓이 닫힐 때까지 반환하지 않는다.
                await socket.Connect();
            }
            catch (Exception e)
            {
                EnqueueLog("[QuestSender] connect failed: " + e.Message);
                LastError = e.Message;
            }
            finally
            {
                socket.OnOpen -= onOpen;
                socket.OnMessage -= onMessage;
                socket.OnError -= onError;
                socket.OnClose -= onClose;

                if (ReferenceEquals(_ws, socket))
                    _ws = null;
            }

            if (!_shouldRun || _quitting)
                break;

            ConnectionStatus = "RECONNECTING";

            int delayMs = Mathf.Max(200, Mathf.RoundToInt(reconnectDelaySeconds * 1000f));
            try
            {
                await Task.Delay(delayMs);
            }
            catch (Exception)
            {
                break;
            }
        }

        _connectLoopRunning = false;

        if (!_quitting)
            ConnectionStatus = _shouldRun ? "OFFLINE" : "STOPPED";
    }

    void CloseSocket()
    {
        WebSocket socket = _ws;
        if (socket == null)
            return;

        try
        {
            // fire-and-forget: 종료 경로에서 main thread를 블로킹하지 않는다.
            _ = socket.Close();
        }
        catch (Exception e)
        {
            LastError = e.Message;
        }
    }

    void OnApplicationQuit()
    {
        _quitting = true;
        _shouldRun = false;
        UnsubscribeInteraction();
        CloseSocket();
    }

    void OnDestroy()
    {
        _quitting = true;
        _shouldRun = false;
        UnsubscribeInteraction();
        CloseSocket();
    }

    // ------------------------------------------------------------------
    // WebSocket 콜백 (Unity API 호출 금지 — 큐에만 넣는다)
    // ------------------------------------------------------------------

    void HandleOpen()
    {
        ConnectionStatus = "CONNECTED";
        LastError = "";
        EnqueueLog("[QuestSender] command socket connected");
    }

    void HandleMessage(byte[] data, int offset, int length)
    {
        if (data == null || length <= 0)
            return;

        // 수신 버퍼는 재사용되므로 즉시 복사한다.
        string text;
        try
        {
            text = Encoding.UTF8.GetString(data, offset, length);
        }
        catch (Exception)
        {
            return;
        }

        _incoming.Enqueue(text);
    }

    void HandleError(string message)
    {
        LastError = message ?? "";
        EnqueueLog("[QuestSender] socket error: " + LastError);
    }

    void HandleClose(WebSocketCloseCode code)
    {
        ConnectionStatus = "CLOSED (" + code + ")";
        EnqueueLog("[QuestSender] socket closed: " + code);
    }

    void EnqueueLog(string message)
    {
        if (logEvents)
            _logQueue.Enqueue(message);
    }

    // ------------------------------------------------------------------
    // Update
    // ------------------------------------------------------------------

    void Update()
    {
        SubscribeInteraction();   // 참조가 런타임에 설정/교체된 경우를 위한 재확인
        DrainLogs();
        DrainIncoming();
        DrainLocalResults();

        bool connected = IsConnected;

        if (connected != _wasConnected)
        {
            _wasConnected = connected;

            if (!connected)
            {
                // 끊긴 뒤 오래된 패킷을 그대로 밀어넣지 않는다.
                _pendingTracking = null;
                _pendingHands = null;
                _eventQueue.Clear();
            }
        }

        if (connected)
        {
            _sendTimer += Time.deltaTime;

            float interval = sendRateHz > 0f ? 1f / sendRateHz : 1f / 30f;
            if (_sendTimer >= interval)
            {
                _sendTimer = 0f;
                _pendingTracking = BuildTrackingPacket();
            }

            if (sendHandJoints)
            {
                _handTimer += Time.deltaTime;
                float handInterval = handJointRateHz > 0f ? 1f / handJointRateHz : 1f / 30f;
                if (_handTimer >= handInterval)
                {
                    _handTimer = 0f;
                    FindSkeletons();
                    _pendingHands = BuildHandJointsPacket();
                }
            }
        }
        else
        {
            _sendTimer = 0f;
            _handTimer = 0f;
        }

        PumpSend();
    }

    void DrainLogs()
    {
        while (_logQueue.TryDequeue(out string message))
            Debug.Log(message);
    }

    void DrainIncoming()
    {
        while (_incoming.TryDequeue(out string text))
            HandleIncomingJson(text);
    }

    void DrainLocalResults()
    {
        while (_localResults.Count > 0)
        {
            LocalResult r = _localResults.Dequeue();
            if (interaction != null)
                interaction.ApplySelectionResult(r.SelectionId, r.Accepted, r.Label, r.Reason);
        }
    }

    void HandleIncomingJson(string text)
    {
        if (string.IsNullOrEmpty(text))
            return;

        IncomingMessage message;
        try
        {
            message = JsonUtility.FromJson<IncomingMessage>(text);
        }
        catch (Exception)
        {
            WarnBadMessageOnce(text);
            return;
        }

        if (message == null || string.IsNullOrEmpty(message.type))
        {
            WarnBadMessageOnce(text);
            return;
        }

        if (interaction == null)
            return;

        switch (message.type)
        {
            case "selection_result":
                interaction.ApplySelectionResult(
                    message.selection_id,
                    message.accepted,
                    message.object_class,
                    message.reason);
                break;

            case "robot_state":
                interaction.ApplyRobotState(message.robot_state);
                break;
        }
    }

    void WarnBadMessageOnce(string text)
    {
        if (_warnedBadMessage) return;
        _warnedBadMessage = true;

        string preview = text.Length > 120 ? text.Substring(0, 120) : text;
        Debug.LogWarning("[QuestSender] 파싱할 수 없는 메시지를 무시했습니다: " + preview, this);
    }

    // ------------------------------------------------------------------
    // 전송
    // ------------------------------------------------------------------

    // 동시에 진행 중인 전송은 항상 1개로 제한한다.
    // (NativeWebSocket 내부 send 큐가 무제한으로 늘어나는 것을 막고 순서를 보장한다.)
    void PumpSend()
    {
        if (_sendTask != null)
        {
            if (!_sendTask.IsCompleted)
                return;

            if (_sendTask.IsFaulted && _sendTask.Exception != null)
                LastError = _sendTask.Exception.GetBaseException().Message;

            _sendTask = null;
        }

        WebSocket socket = _ws;
        if (socket == null || SafeState() != WebSocketState.Open)
            return;

        string next = null;

        if (_eventQueue.Count > 0)
            next = _eventQueue.Dequeue();
        else if (_pendingTracking != null)
        {
            next = _pendingTracking;
            _pendingTracking = null;
        }
        else if (_pendingHands != null)
        {
            // 우선순위 최하위: 이벤트·tracking 이 먼저 나간다.
            next = _pendingHands;
            _pendingHands = null;
        }

        if (next == null)
            return;

        try
        {
            // SendText는 호출 스레드를 블로킹하므로 워커 스레드에서 실행한다.
            _sendTask = Task.Run(() => socket.SendText(next));
        }
        catch (Exception e)
        {
            LastError = e.Message;
            _sendTask = null;
        }
    }

    void EnqueueEvent(string json)
    {
        while (_eventQueue.Count >= Mathf.Max(1, maxQueuedEventMessages))
            _eventQueue.Dequeue();

        _eventQueue.Enqueue(json);
    }

    void HandleSelectionLocked(int selectionId, Vector2 lockedUv)
    {
        if (IsConnected)
        {
            EnqueueEvent(BuildLockPacket(selectionId, lockedUv));
            return;
        }

        // 서버가 없을 때: HMD가 로봇 명령이나 ABORT를 만들지 않는다.
        // standalone 테스트면 mock accept, 아니면 명시적 사유로 reject 한다.
        bool autoAccept = interaction != null && interaction.standaloneAutoAccept;

        _localResults.Enqueue(new LocalResult
        {
            SelectionId = selectionId,
            Accepted = autoAccept,
            Label = autoAccept && interaction != null ? interaction.standaloneMockLabel : "",
            Reason = autoAccept ? "" : "command_socket_disconnected"
        });
    }

    // ------------------------------------------------------------------
    // JSON 빌드 (NaN/Infinity가 절대 들어가지 않도록 직접 작성)
    // ------------------------------------------------------------------

    string BuildTrackingPacket()
    {
        DualCursorDwellController it = interaction;

        bool trackingValid = it != null && it.TrackingValid;
        bool headValid = it != null && it.HeadTrackingValid;
        bool handValid = it != null && it.HandTrackingValid;
        bool pointerValid = it != null && it.PointerValid;
        bool headOnVideo = it != null && it.HeadOnVideo;
        bool handOnVideo = it != null && it.HandOnVideo;

        Vector2 head = it != null ? it.HeadUv : new Vector2(0.5f, 0.5f);
        Vector2 hand = it != null ? it.HandUv : new Vector2(0.5f, 0.5f);

        float distance = it != null ? it.AlignmentDistance : -1f;
        float dwell = it != null ? it.DwellProgress : 0f;

        string state = it != null ? it.State.ToString() : "Unavailable";
        int selectionId = it != null ? it.CurrentSelectionId : 0;

        float handConfidence = gestureStates != null ? gestureStates.HandTrackingConfidence : 0f;

        _sequence++;
        LastSequence = _sequence;

        _sb.Length = 0;
        _sb.Append('{');
        AppendString("type", "tracking", true);
        AppendInt("sequence", _sequence);
        AppendLong("timestamp_ms", NowMs());
        AppendBool("tracking_valid", trackingValid);
        AppendBool("head_valid", headValid);
        AppendBool("hand_valid", handValid);
        AppendBool("pointer_valid", pointerValid);
        AppendBool("head_on_video", headOnVideo);
        AppendBool("hand_on_video", handOnVideo);
        AppendFloat("head_x", head.x, 0.5f);
        AppendFloat("head_y", head.y, 0.5f);
        AppendFloat("hand_x", hand.x, 0.5f);
        AppendFloat("hand_y", hand.y, 0.5f);
        AppendBool("aligned", it != null && it.IsAligned);
        AppendFloat("alignment_distance", distance, -1f);   // 유효하지 않으면 -1
        AppendFloat("dwell_progress", dwell, 0f);
        AppendString("interaction_state", state, false);
        AppendInt("selection_id", selectionId);
        AppendFloat("hand_tracking_confidence", handConfidence, 0f);
        AppendActiveStateArrays();
        _sb.Append('}');

        return _sb.ToString();
    }

    string BuildLockPacket(int selectionId, Vector2 lockedUv)
    {
        float dwellSeconds = interaction != null ? interaction.LastDwellSeconds : 0f;

        _sequence++;
        LastSequence = _sequence;

        _sb.Length = 0;
        _sb.Append('{');
        AppendString("type", "selection_lock", true);
        AppendInt("sequence", _sequence);
        AppendLong("timestamp_ms", NowMs());
        AppendInt("selection_id", selectionId);
        AppendFloat("locked_x", lockedUv.x, 0.5f);
        AppendFloat("locked_y", lockedUv.y, 0.5f);
        AppendFloat("dwell_seconds", dwellSeconds, 0f);
        _sb.Append('}');

        return _sb.ToString();
    }

    // 세 배열은 길이와 순서가 반드시 동일해야 한다 (Linux 파서 계약).
    void AppendActiveStateArrays()
    {
        int count = gestureStates != null ? gestureStates.Count : 0;

        _sb.Append(",\"active_labels\":[");
        for (int i = 0; i < count; i++)
        {
            if (i > 0) _sb.Append(',');
            AppendQuoted(gestureStates.GetLabel(i));
        }
        _sb.Append(']');

        _sb.Append(",\"active_values\":[");
        for (int i = 0; i < count; i++)
        {
            if (i > 0) _sb.Append(',');
            _sb.Append(gestureStates.IsActive(i) ? "true" : "false");
        }
        _sb.Append(']');

        _sb.Append(",\"active_seconds\":[");
        for (int i = 0; i < count; i++)
        {
            if (i > 0) _sb.Append(',');
            AppendNumber(Sanitize(gestureStates.GetActiveSeconds(i), 0f));
        }
        _sb.Append(']');
    }

    void AppendString(string key, string value, bool first)
    {
        if (!first) _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(':');
        AppendQuoted(value);
    }

    void AppendBool(string key, bool value)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(':');
        _sb.Append(value ? "true" : "false");
    }

    void AppendInt(string key, int value)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(':');
        _sb.Append(value.ToString(CultureInfo.InvariantCulture));
    }

    void AppendLong(string key, long value)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(':');
        _sb.Append(value.ToString(CultureInfo.InvariantCulture));
    }

    void AppendFloat(string key, float value, float fallback)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(':');
        AppendNumber(Sanitize(value, fallback));
    }

    void AppendNumber(float value)
    {
        _sb.Append(value.ToString("0.######", CultureInfo.InvariantCulture));
    }

    static float Sanitize(float value, float fallback)
    {
        return float.IsNaN(value) || float.IsInfinity(value) ? fallback : value;
    }

    void AppendQuoted(string value)
    {
        _sb.Append('"');

        if (!string.IsNullOrEmpty(value))
        {
            for (int i = 0; i < value.Length; i++)
            {
                char c = value[i];
                switch (c)
                {
                    case '"': _sb.Append("\\\""); break;
                    case '\\': _sb.Append("\\\\"); break;
                    case '\n': _sb.Append("\\n"); break;
                    case '\r': _sb.Append("\\r"); break;
                    case '\t': _sb.Append("\\t"); break;
                    default:
                        if (c < 0x20)
                            _sb.Append("\\u").Append(((int)c).ToString("x4", CultureInfo.InvariantCulture));
                        else
                            _sb.Append(c);
                        break;
                }
            }
        }

        _sb.Append('"');
    }

    // ------------------------------------------------------------------
    // 손 관절 (hand_joints) — 제스처 의도·인식 평가용 원시 기록
    //   {"type":"hand_joints","sequence":n,"timestamp_ms":t,
    //    "head":{"p":[x,y,z],"q":[x,y,z,w]},
    //    "left":{"valid":b,"high":b,"ids":[...],"p":[x,y,z,...],"q":[x,y,z,w,...]},"right":{...}}
    //   위치는 월드 좌표(m), 회전은 월드 쿼터니언. sequence 는 직전 tracking 패킷과 같은 번호.
    // 씬에 이미 있는 OpenXR 손 골격(OVRSkeleton, HandLeft/XRHandLeft, HandRight/XRHandRight)을 찾아 쓴다.
    // ------------------------------------------------------------------

    void FindSkeletons()
    {
        if (_leftSkeleton != null && _rightSkeleton != null)
            return;

        _skeletonSearchTimer -= Time.deltaTime;
        if (_skeletonSearchTimer > 0f)
            return;
        _skeletonSearchTimer = 1f;   // 못 찾았으면 1초마다 다시 찾는다

        foreach (OVRSkeleton s in FindObjectsOfType<OVRSkeleton>())
        {
            OVRSkeleton.SkeletonType t = s.GetSkeletonType();
            if (t == OVRSkeleton.SkeletonType.HandLeft || t == OVRSkeleton.SkeletonType.XRHandLeft)
                _leftSkeleton = s;
            else if (t == OVRSkeleton.SkeletonType.HandRight || t == OVRSkeleton.SkeletonType.XRHandRight)
                _rightSkeleton = s;
        }
    }

    string BuildHandJointsPacket()
    {
        _sb.Length = 0;
        _sb.Append('{');
        AppendString("type", "hand_joints", true);
        AppendInt("sequence", _sequence);
        AppendLong("timestamp_ms", NowMs());

        Transform head = interaction != null ? interaction.headOrigin : null;
        if (head != null)
        {
            _sb.Append(",\"head\":{");
            AppendVector3("p", head.position, true);
            AppendQuaternion("q", head.rotation);
            _sb.Append('}');
        }

        AppendHand("left", _leftSkeleton);
        AppendHand("right", _rightSkeleton);
        _sb.Append('}');
        return _sb.ToString();
    }

    void AppendHand(string key, OVRSkeleton skeleton)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(":{");

        bool valid = skeleton != null && skeleton.IsInitialized && skeleton.IsDataValid;
        _sb.Append("\"valid\":").Append(valid ? "true" : "false");
        _sb.Append(",\"high\":").Append(valid && skeleton.IsDataHighConfidence ? "true" : "false");

        IList<OVRBone> bones = valid ? skeleton.Bones : null;
        if (bones != null && bones.Count > 0)
        {
            _sb.Append(",\"ids\":[");
            for (int i = 0; i < bones.Count; i++)
            {
                if (i > 0) _sb.Append(',');
                _sb.Append(((int)bones[i].Id).ToString(CultureInfo.InvariantCulture));
            }
            _sb.Append("],\"p\":[");
            for (int i = 0; i < bones.Count; i++)
            {
                Vector3 p = bones[i].Transform != null ? bones[i].Transform.position : Vector3.zero;
                if (i > 0) _sb.Append(',');
                AppendNumber(Sanitize(p.x, 0f)); _sb.Append(',');
                AppendNumber(Sanitize(p.y, 0f)); _sb.Append(',');
                AppendNumber(Sanitize(p.z, 0f));
            }
            _sb.Append("],\"q\":[");
            for (int i = 0; i < bones.Count; i++)
            {
                Quaternion q = bones[i].Transform != null ? bones[i].Transform.rotation : Quaternion.identity;
                if (i > 0) _sb.Append(',');
                AppendNumber(Sanitize(q.x, 0f)); _sb.Append(',');
                AppendNumber(Sanitize(q.y, 0f)); _sb.Append(',');
                AppendNumber(Sanitize(q.z, 0f)); _sb.Append(',');
                AppendNumber(Sanitize(q.w, 1f));
            }
            _sb.Append(']');
        }
        _sb.Append('}');
    }

    void AppendVector3(string key, Vector3 v, bool first)
    {
        if (!first) _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(":[");
        AppendNumber(Sanitize(v.x, 0f)); _sb.Append(',');
        AppendNumber(Sanitize(v.y, 0f)); _sb.Append(',');
        AppendNumber(Sanitize(v.z, 0f));
        _sb.Append(']');
    }

    void AppendQuaternion(string key, Quaternion q)
    {
        _sb.Append(',');
        AppendQuoted(key);
        _sb.Append(":[");
        AppendNumber(Sanitize(q.x, 0f)); _sb.Append(',');
        AppendNumber(Sanitize(q.y, 0f)); _sb.Append(',');
        AppendNumber(Sanitize(q.z, 0f)); _sb.Append(',');
        AppendNumber(Sanitize(q.w, 1f));
        _sb.Append(']');
    }

    static long NowMs()
    {
        return DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
    }

    WebSocketState SafeState()
    {
        WebSocket socket = _ws;
        if (socket == null)
            return WebSocketState.Closed;

        try
        {
            return socket.State;
        }
        catch (Exception)
        {
            return WebSocketState.Closed;
        }
    }

    void WarnMissingRefsOnce()
    {
        if (_warnedMissingRefs) return;
        if (interaction != null) return;

        _warnedMissingRefs = true;
        Debug.LogError(
            "[QuestSender] interaction(DualCursorDwellController)이 연결되지 않았습니다. " +
            "tracking 패킷은 tracking_valid=false 로만 전송됩니다.", this);
    }

    // Linux -> HMD 수신 메시지. JsonUtility는 없는 필드를 기본값으로 둔다.
    [Serializable]
    class IncomingMessage
    {
        public string type = "";
        public int selection_id = 0;
        public bool accepted = false;
        public string object_class = "";
        public string reason = "";
        public string robot_state = "";
    }
}
