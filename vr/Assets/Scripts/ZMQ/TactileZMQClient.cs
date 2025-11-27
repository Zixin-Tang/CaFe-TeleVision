using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using AsyncIO;
using NetMQ;
using NetMQ.Sockets;
using System.Net.Sockets;
using System.Threading;
using System;
using Python.Runtime;

public static class PythonPickleHelper
{
    public static List<int>[] extractTactileFlag(string leftSerialNumber, string rightSerialNumber, byte[] pickleData)
    {
        using (Py.GIL())  // 初始化 Python 环境
        {
            List<int> left_flag = new List<int>();
            List<int> right_flag = new List<int>();
            dynamic pickle = Py.Import("pickle");
            dynamic data = pickle.loads(pickleData);
            left_flag = new List<int>(data[leftSerialNumber]["flag"].tolist().As<int[]>());
            right_flag = new List<int>(data[rightSerialNumber]["flag"].tolist().As<int[]>());
            return new List<int>[] {left_flag, right_flag};
        }
    }

    public static byte[] getRequestMessage(string method)
    {
        using (Py.GIL()) // 初始化 Python 环境
        {
            dynamic pickle = Py.Import("pickle");
            dynamic dict = new PyDict();
            dict["method"] = method.ToPython(); // 构造 Python 字典 

            // 序列化为 pickle 二进制数据
            byte[] reqMessage = pickle.dumps(dict).As<byte[]>();

            return reqMessage;
        }
    }
}


public class TactileZMQClient : MonoBehaviour
{
    public string leftSerialNumber = "D20487";
    public string rightSerialNumber = "D20489";
    public string ip;
    public int port = 6003;
    public string method = "all_images";
    public int freq = 30;



    private Thread _zmqThread;
    private RequestSocket _socket;
    private bool _isRunning = true;


    private bool _leftVis = false;
    private bool _rightVis = false;

    public bool LeftVis
    {
        get { return _leftVis; }
    }

    public bool RightVis
    {
        get { return _rightVis; }
    }


    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
    }


    void Start()
    {
        // 初始化 Python 环境（仅在运行时需要）
        InitializePythonEngine();

        // 启动 ZMQ 通信线程
        _zmqThread = new Thread(ZMQThreadWorker);
        _zmqThread.IsBackground = true;
        _zmqThread.Start();
    }

    void OnDestroy()
    {
        _isRunning = false;
        _zmqThread?.Join(); // 等待线程结束
        _socket?.Dispose();
        NetMQConfig.Cleanup(true);

        // 清理 Python 环境（防止内存泄漏）
        if (PythonEngine.IsInitialized)
            PythonEngine.Shutdown();
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        OnDestroy();
    }

    private void InitializePythonEngine()
    {
        if (!PythonEngine.IsInitialized)
        {
            // 设置 Python DLL 路径（必须放在 Initialize 前）
            Runtime.PythonDLL = @"C:\Users\hkclr_user\AppData\Local\Programs\Python\Python310\python310.dll";
            PythonEngine.Initialize();
            PythonEngine.BeginAllowThreads(); // 允许多线程调用
        }
    }

    private void ZMQThreadWorker()
    {
        _socket = new RequestSocket();
        string addr = $"tcp://{ip}:{port}";

        try
        {
            _socket.Connect(addr);
            Debug.Log($"TactileZMQClient attempting to connect to {addr} ...");

            while (_isRunning)
            {
                // 发送请求（调用 Python 生成 Pickle 数据）
                byte[] request = PythonPickleHelper.getRequestMessage(method);
                _socket.SendFrame(request);

                // 接收响应
                byte[] reply = _socket.ReceiveFrameBytes();
                List<int>[] flag_list = PythonPickleHelper.extractTactileFlag(leftSerialNumber, rightSerialNumber, reply);

                _leftVis = flag_list[0].Contains(1);
                _rightVis = flag_list[1].Contains(1);

                //Debug.Log($"left: {_leftVis}  right: {_rightVis}");

                Thread.Sleep(1000/ freq); // 控制请求频率
            }
        }
        catch (Exception ex)
        {
            Debug.LogError($"ZMQ 线程异常: {ex}");
        }
        finally
        {
            _socket?.Dispose();
        }
    }
}