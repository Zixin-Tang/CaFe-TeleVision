using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using AsyncIO;
using NetMQ;
using NetMQ.Sockets;
using Newtonsoft.Json;
using System.Net.Sockets;
using System.Threading;
using System;


public class ArmZMQClient : MonoBehaviour
{
    public string ip;
    public int port = 6002;
    public int freq = 30;
    public string note = "reciceiving hand to torso pose for situated visualization";
    private Thread _zmqThread;
    private bool _isRunning = true;

    private RequestSocket _socket;

    private Vector3 _p_LeftFlange2TorsoEnd, _p_RightFlange2TorsoEnd;

    public Vector3 p_LeftFlange2TorsoEnd
    {
        get { return _p_LeftFlange2TorsoEnd; }
    }

    public Vector3 p_RightFlange2TorsoEnd
    {
        get { return _p_RightFlange2TorsoEnd; }
    }


    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
    }


    void Start()
    {
        // 启动 ZMQ 通信线程
        _zmqThread = new Thread(ZMQThreadWorker);
        _zmqThread.IsBackground = true;
        _zmqThread.Start();
    }

    private void ZMQThreadWorker()
    {
        _socket = new RequestSocket();
        string addr = $"tcp://{ip}:{port}";

        try
        {
            _socket.Connect(addr);
            Debug.Log($"ArmZMQClient attempting to connect to {addr} ...");

            while (_isRunning)
            {
                string request = "request";
                _socket.SendFrame(request);
                string response = _socket.ReceiveFrameString();
                //Debug.LogError($"ArmZMQ********{response}");
                var data = JsonConvert.DeserializeObject<Dictionary<string, List<float>>>(response);

                List<float> leftPositionFlange2TorsoEnd = data["left"];
                List<float> rightPositionFlange2TorsoEnd = data["right"];

                _p_LeftFlange2TorsoEnd = new Vector3(leftPositionFlange2TorsoEnd[0], leftPositionFlange2TorsoEnd[1], leftPositionFlange2TorsoEnd[2]);
                _p_RightFlange2TorsoEnd = new Vector3(rightPositionFlange2TorsoEnd[0], rightPositionFlange2TorsoEnd[1], rightPositionFlange2TorsoEnd[2]);
                
                Thread.Sleep(1000 / freq); // 控制请求频率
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

    void OnDestroy()
    {
        _isRunning = false;
        _zmqThread?.Join(); // 等待线程结束
        _socket?.Dispose();
        NetMQConfig.Cleanup(true);
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        OnDestroy();
    }
}
