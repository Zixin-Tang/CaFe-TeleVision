using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using NetMQ;
using NetMQ.Sockets;
using AsyncIO;
using UnityEngine;

public class NeckZMQServer : MonoBehaviour
{
    public FlirE46Controller neck;
    public string ip = "192.168.10.30";
    public int port = 6001;
    public string sendDataType = "json";

    private Thread _zmqThread;
    private bool _isRunning = true;


    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
    }


    IEnumerator Start()
    {
        // 等待serialPort就绪
        yield return new WaitUntil(() => neck != null && neck.serialPort.IsOpen);

        // 启动 ZMQ 通信线程
        _zmqThread = new Thread(ZMQThreadWorker);
        _zmqThread.IsBackground = true;
        _zmqThread.Start();
    }

    private void ZMQThreadWorker()
    {
        string addr = $"tcp://{ip}:{port}";
        using (var _socket = new ResponseSocket())
        {
            try
            {
                _socket.Bind(addr);
                Debug.Log($"NeckZMQServer bound to {addr} ...");

                while (_isRunning)
                {
                    string request = _socket.ReceiveFrameString();

                    //Debug.LogError($"Received: {request}");
                    NeckState curr_state = GetNeckState();

                    if (sendDataType == "json")
                    {
                        _socket.SendFrame(JsonUtility.ToJson(curr_state));
                    }
                    else
                    {
                        _socket.SendFrame(GetByteState(curr_state));
                    }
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

    void OnDestroy()
    {
        _isRunning = false;
        _zmqThread?.Join(); // 等待线程结束
        NetMQConfig.Cleanup(true);
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        OnDestroy(); // 等待线程结束
    }
    [System.Serializable]
    public class NeckState
    {
        public float panAngle;
        public float tiltAngle;
    }



    NeckState GetNeckState()
    {
        return new NeckState
        {
            panAngle = neck.currPanAngle,
            tiltAngle = neck.currTiltAngle
        };
    }


    byte[] GetByteState(NeckState state)
    {
        byte[] buffer = new byte[8]; // 2float(2*4)
        int offset = 0;

        // 写入 
        Buffer.BlockCopy(BitConverter.GetBytes(state.panAngle), 0, buffer, offset, 4);
        offset += 4;
        Buffer.BlockCopy(BitConverter.GetBytes(state.tiltAngle), 0, buffer, offset, 4);
        offset += 4;


        return buffer;
    }

}
