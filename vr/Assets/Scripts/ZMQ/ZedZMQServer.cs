using System;
using System.Threading;
using System.Collections;
using NetMQ;
using NetMQ.Sockets;
using AsyncIO;
using UnityEngine;
using sl;

public class ZedZMQServer : MonoBehaviour
{
    public ZEDRenderingPlane camera;
    public string ip = "192.168.10.30";
    public int port = 7000;
    public int imgHeight = 480;
    public int imgWidth = 640;
    [Range(1, 100)] public int jpegQuality = 100;

    private Thread _serverThread;
    private bool _isRunning = true;
    private ZEDManager zedManager;
    private Texture2D _targetTexture;
    private byte[] _currentFrameData;
    private bool _frameReady = false;

    // 动态材质相关
    private Material _flipMaterial;
    private RenderTexture _tempRT;

    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
    }

    IEnumerator Start()
    {
        zedManager = FindObjectOfType<ZEDManager>();
        // 等待相机纹理就绪
        yield return new WaitUntil(() => camera != null && camera.TextureEye != null);

        // 初始化Shader和材质
        InitializeShaderResources();

        _serverThread = new Thread(ZMQThreadWorker)
        {
            IsBackground = true
        };
        _serverThread.Start();
    }

    void InitializeShaderResources()
    {
        // 创建Shader
        var shader = Shader.Find("Hidden/DynamicFlipRGB");
        if (shader == null)
        {
            shader = CreateDefaultShader();
        }

        // 创建材质
        _flipMaterial = new Material(shader);

        // 创建临时RenderTexture
        _tempRT = new RenderTexture(imgWidth, imgHeight, 0, RenderTextureFormat.ARGB32)
        {
            wrapMode = TextureWrapMode.Clamp,
            filterMode = FilterMode.Bilinear
        };
    }

    Shader CreateDefaultShader()
    {
        // 如果以上都不可行，使用回退方案
        Debug.LogWarning("Cannot findHidden/DynamicFlipRGB shader, using Unlit/Texture as default shader");
        return Shader.Find("Unlit/Texture");
    }

    void Update()
    {
        if (!_frameReady && zedManager != null && zedManager.IsZEDReady)
        {
            if (camera.TextureEye != null)
            {
                ProcessCameraFrame();
            }
        }
    }

    void ProcessCameraFrame()
    {
        // 安全验证链
        if (!_isRunning) return;
        if (zedManager == null || !zedManager.IsZEDReady)
        {
            Debug.LogWarning("ZedZMQServer zedManager is not prepared");
            return;
        }
        if (camera == null || camera.TextureEye == null)
        {
            Debug.LogWarning("ZedZMQServer camera is not prepared");
            return;
        }
        if (_flipMaterial == null)
        {
            Debug.LogWarning("ZedZMQServer _flipMaterial is not prepared");
            return;
        }
        if (_tempRT == null)
        {
            Debug.LogWarning("ZedZMQServer _tempRT is not prepared");
            return;
        }

        Graphics.Blit(camera.TextureEye, _tempRT, _flipMaterial);

        Texture2D readableTex = new Texture2D(_tempRT.width, _tempRT.height, TextureFormat.RGB24, false);
        RenderTexture.active = _tempRT;
        readableTex.ReadPixels(new UnityEngine.Rect(0, 0, _tempRT.width, _tempRT.height), 0, 0);
        readableTex.Apply();
        _currentFrameData = readableTex.EncodeToJPG(jpegQuality);
        //System.IO.File.WriteAllBytes("zzz.jpg", _currentFrameData);
        RenderTexture.active = null;

        Destroy(readableTex);

        _frameReady = true;
    }

    void ZMQThreadWorker()
    {
        string addr = $"tcp://{ip}:{port}";
        using (var server = new ResponseSocket())
        {
            try
            {
                server.Bind(addr);
                Debug.Log($"ZedZMQServer bound to {addr}");

                while (_isRunning)
                {
                    string request = server.ReceiveFrameString();

                    while (!_frameReady && _isRunning)
                    {
                        Thread.Sleep(1);
                    }

                    if (_isRunning && _currentFrameData != null)
                    {
                        server.SendFrame(_currentFrameData);
                        _frameReady = false;
                    }
                }
            }
            catch (Exception e)
            {
                Debug.LogError($"ZedZMQServer error: {e}");
            }
        }
    }

    void OnDestroy()
    {
        _isRunning = false;
        NetMQConfig.Cleanup(true);

        if (_serverThread != null && _serverThread.IsAlive)
            _serverThread.Join();

        if (_flipMaterial != null)
        {
            Destroy(_flipMaterial);
        }

        if (_tempRT != null)
            _tempRT.Release();
    }

    void OnApplicationQuit()
    {
        OnDestroy();
    }
}