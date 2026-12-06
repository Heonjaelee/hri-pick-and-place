// VideoReceiver.cs
// PC가 보내는 스테레오 카메라 Left RGB(JPEG)를 수신해서 화면에 표시
// 의존성: NativeWebSocket

using UnityEngine;
using UnityEngine.UI;
using Meta.Net.NativeWebSocket;
public class VideoReceiver : MonoBehaviour
{
    public string pcAddress = "ws://127.0.0.1:8765";   // PC IP로 변경 완료 
    
    public bool connectOnStart = true;

    public bool IsConnected => ws != null && ws.State == WebSocketState.Open;
    public bool HasReceivedFrame { get; private set; }
    public RawImage videoScreen;                          // 작업자가 보는 화면

    WebSocket ws;
    Texture2D tex;
    byte[] pending = null;

    async void Start()
    {
        Debug.Log("VideoReceiver Start");
        Debug.Log($"Connecting to {pcAddress}");

        tex = new Texture2D(2, 2, TextureFormat.RGB24, false);
        videoScreen.texture = tex;

        if (!connectOnStart)
        {
            Debug.Log("connectOnStart = false");
            return;
        }

        ws = new WebSocket(pcAddress);

        ws.OnMessage += (bytes, offset, length) =>
        {
            pending = new byte[length];
            System.Buffer.BlockCopy(bytes, offset, pending, 0, length);
        };

        ws.OnOpen += () =>
        {
            Debug.Log("Video WebSocket connected");
        };

        ws.OnError += (e) =>
        {
            Debug.LogError("Video WebSocket error: " + e);
        };

        ws.OnClose += (code) =>
        {
            Debug.LogError($"Video WebSocket closed: {code}");
        };

        try
        {
            await ws.Connect();
            Debug.Log("Video Connect() returned");
        }
        catch (System.Exception e)
        {
            Debug.LogException(e);
        }
    }
    void Update()
    {
        if (pending != null)
        {
            tex.LoadImage(pending);
            HasReceivedFrame = true;
            pending = null;
        }
    }

    async void OnApplicationQuit()
    {
        if (ws != null) await ws.Close();
    }
}
