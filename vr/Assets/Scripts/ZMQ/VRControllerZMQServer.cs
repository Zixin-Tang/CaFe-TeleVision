using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using NetMQ;
using NetMQ.Sockets;
using AsyncIO;
using UnityEngine;




public class VRControllerZMQServer : MonoBehaviour
{

    public string ip= "192.168.10.30";
    public int port = 6004;
    public string sendDataType = "json";
    public string note = "";

    private Thread _serverThread;
    private bool _isRunning = true;
    private bool tmp = false;

    void Awake()
    {
        AsyncIO.ForceDotNet.Force();
    }

    void Start()
    {
        if (sendDataType == null || (sendDataType != "json" && sendDataType != "bytes"))
        {
            Debug.LogError($"Send Data Type can only be set as json or bytes, {sendDataType} is not supported.");
        }

        // 启动 ZMQ REP Server 线程
        _serverThread = new Thread(ZMQThreadWorker);
        _serverThread.IsBackground = true;
        _serverThread.Start();
    }
    void Update()
    {

        GetControllerState();
    }
    void ZMQThreadWorker()
    {
        string addr = $"tcp://{ip}:{port}"; // 使用 * 代替具体 IP 地址
        using (var server = new ResponseSocket())
        {
            try
            {
                server.Bind(addr);
                Debug.Log($"VRControllerZMQServer bound to {addr}");
                while (_isRunning)
                {
                    string request = server.ReceiveFrameString();

                    //Debug.LogError($"Received: {request}");
                    VRControllerState curr_state = GetControllerState();

                    if (sendDataType == "json")
                    {
                        server.SendFrame(JsonUtility.ToJson(curr_state));
                    }
                    else
                    {
                        server.SendFrame(GetByteState(curr_state));
                    }
                }
            }
            catch (Exception e)
            {
                Debug.LogError($"Server error: {e}");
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
        NetMQConfig.Cleanup(true);
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        // 关闭线程
        OnDestroy();
    }

    ///////////////////////
    [System.Serializable]
    public class VRControllerState
    {
        // left
        //public float leftIndexTrigger;
        public bool leftHandTrigger;
        public bool leftIndexTrigger;
        public bool leftButtonX;
        public bool leftButtonY;
        public float leftThumbStickX;
        public float leftThumbStickY;

        // right
        //public float rightIndexTrigger;
        public bool rightHandTrigger;
        public bool rightIndexTrigger;
        public bool rightButtonA;
        public bool rightButtonB;
        public float rightThumbStickX;
        public float rightThumbStickY;

    }



    VRControllerState GetControllerState()
    {
        //if (OVRInput.Get(OVRInput.Axis1D.SecondaryHandTrigger) < 0.5f)
        //{
        //    Debug.LogError($"{OVRInput.Get(OVRInput.Axis1D.SecondaryHandTrigger)}");
        //}
        return new VRControllerState
        {
            leftHandTrigger = OVRInput.Get(OVRInput.Axis1D.PrimaryHandTrigger) > 0.001f,
            leftIndexTrigger = OVRInput.Get(OVRInput.Axis1D.PrimaryIndexTrigger) > 0.001f,
            leftButtonX = OVRInput.Get(OVRInput.Button.One, OVRInput.Controller.LTouch),  // X (left) - Button.One 
            leftButtonY = OVRInput.Get(OVRInput.Button.Two, OVRInput.Controller.LTouch),  // Y (left) - Button.Two  
            leftThumbStickX = OVRInput.Get(OVRInput.Axis2D.PrimaryThumbstick).x,
            leftThumbStickY = OVRInput.Get(OVRInput.Axis2D.PrimaryThumbstick).y,


            //rightIndexTrigger = OVRInput.Get(OVRInput.Axis1D.SecondaryIndexTrigger),  // float
            rightHandTrigger = OVRInput.Get(OVRInput.Axis1D.SecondaryHandTrigger) > 0.001f,
            rightIndexTrigger = OVRInput.Get(OVRInput.Axis1D.SecondaryIndexTrigger) > 0.001f,
            rightButtonA = OVRInput.Get(OVRInput.Button.One, OVRInput.Controller.RTouch),  // A (right) - Button.One 
            rightButtonB = OVRInput.Get(OVRInput.Button.Two, OVRInput.Controller.RTouch),  // B (right) - Button.Two  
            rightThumbStickX = OVRInput.Get(OVRInput.Axis2D.SecondaryThumbstick).x,
            rightThumbStickY = OVRInput.Get(OVRInput.Axis2D.SecondaryThumbstick).y
        };
    }







    byte[] GetByteState(VRControllerState state)
    {
        byte[] buffer = new byte[24]; // 4bool+2float+4bool+2float(4+2*4+4+2*4)
        int offset = 0;

        // 写入 
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftHandTrigger), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftIndexTrigger), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftButtonX), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftButtonY), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftThumbStickX), 0, buffer, offset, 4);
        offset += 4;
        Buffer.BlockCopy(BitConverter.GetBytes(state.leftThumbStickY), 0, buffer, offset, 4);
        offset += 4;


        Buffer.BlockCopy(BitConverter.GetBytes(state.rightHandTrigger), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.rightIndexTrigger), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.rightButtonA), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.rightButtonB), 0, buffer, offset, 1);
        offset += 1;
        Buffer.BlockCopy(BitConverter.GetBytes(state.rightThumbStickX), 0, buffer, offset, 4);
        offset += 4;
        Buffer.BlockCopy(BitConverter.GetBytes(state.rightThumbStickY), 0, buffer, offset, 4);
        offset += 4;

        return buffer;
    }
}