using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using NetMQ;
using NetMQ.Sockets;
using AsyncIO;
using UnityEngine;



public class RealsenseZMQServer : MonoBehaviour
{
    public GameObject camera;
    public string ip = "192.168.10.30";
    public int port = 7000;
    [Range(1, 100)] public int jpegQuality = 100;

    private Thread _serverThread;
    private bool _isRunning = true;
    private Texture2D frameTexture;

    private Renderer _cameraRender;
    private Texture2D _targetTexture;
    private byte[] _currentFrameData;
    private bool _frameReady;




    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
        _cameraRender = camera.GetComponent<Renderer>();

        // 初始化纹理对象
        _targetTexture = new Texture2D(2, 2, TextureFormat.RGB24, false);

    }

    // Start is called before the first frame update
    void Start()
    {

        // 启动 ZMQ REP Server 线程
        _serverThread = new Thread(ZMQThreadWorker);
        _serverThread.IsBackground = true;
        _serverThread.Start();
    }


    void Update()
    {
        if (!_frameReady)
        {
            if (_cameraRender == null)
            {
                Debug.LogWarning("Realsense Renderer has not been initialized");
                return;
            }

            if (_cameraRender.material == null)
            {
                Debug.LogWarning("Realsense Material has not been initialized");
                return;
            }

            Texture2D _sourceTexture = _cameraRender.material.mainTexture as Texture2D;
            if (_sourceTexture == null)
            {
                Debug.LogWarning("Realsense material.mainTexture has not been prepared yet");
                return;
            }


            if (_sourceTexture.format == TextureFormat.RGB24)
            {
                _targetTexture = _sourceTexture;
                _currentFrameData = _targetTexture.EncodeToJPG(jpegQuality);
                //System.IO.File.WriteAllBytes("rrr.jpg", _currentFrameData);
            }
            else
            {
                Debug.LogError("Realsense material.mainTexture is Texture2D, but its format is not TextureFormat.RGB24");
                return;
            }

            //Debug.Log($"RenderTexture 格式: {_frameTexture.format}");
            _frameReady = true; // 避免重复检查
        }
    }


    void ZMQThreadWorker()
    {
        string addr = $"tcp://{ip}:{port}"; // 使用 * 代替具体 IP 地址
        using (var server = new ResponseSocket())
        {
            try
            {
                server.Bind(addr);
                Debug.Log($"RealsenseZMQServer bound to {addr}");
                while (_isRunning)
                {
                    string request = server.ReceiveFrameString();
                    //Debug.LogError("request");
                    // 等待新帧准备就绪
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
                Debug.LogError($"RealsenseZMQServer error: {e}");
            }
        }
    }



    void OnDestroy()
    {
        // 关闭线程
        _isRunning = false;
        NetMQConfig.Cleanup(block: true);
        if (_serverThread != null && _serverThread.IsAlive)
            _serverThread.Join();
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        // 关闭线程
        _isRunning = false;
        NetMQConfig.Cleanup(block: true);
        if (_serverThread != null && _serverThread.IsAlive)
            _serverThread.Join();
    }


}