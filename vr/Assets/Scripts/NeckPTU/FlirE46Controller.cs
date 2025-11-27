using System.Collections;
using System.Collections.Generic;
using System;
using System.IO;
using System.IO.Ports;
using UnityEngine;

public class FlirE46Controller : MonoBehaviour
{
    [Header("Neck Teleoperation Settings")]
    public bool enableNeck = false;
    public float ema_factor = 0.1f;
    // the pose of this camera is related to the IMU pose of HMD
    public Camera centerCamera;
    private Quaternion HMD_rotation = Quaternion.identity;


    [Header("Serial Port Settings")]
    public string portName = "COM3"; // 根据实际串口修改
    public int baudRate = 9600;    // E46常用波特率

    [Header("PTU Angles")]
    public float currPanAngle = 0f;  // 水平角度
    public float currTiltAngle = 0f; // 俯仰角度



    private SerialPort _serialPort;
    private float panAngle2Command, tiltAngle2Command; 
    private float panCommand2Angle, tiltCommand2Angle;
    private int maxPanCommand, maxTiltCommand, minPanCommand, minTiltCommand;

    private float cachedEMApanAngle = 0f, cachedEMAtiltAngle = 0f;  // cache angle for EMA
    private int pan_command, tilt_command;


    public SerialPort serialPort
    {
        get { return _serialPort; }
    }




    // Define step value for animation
    private float step;

    // for Filter Evaluation
    private bool checkFilter = false;
    private StreamWriter freq_file = null;
    private StreamWriter raw_file = null;
    private StreamWriter exp_file = null;


    void Awake()
    {
        _serialPort = new SerialPort(portName, baudRate);
        _serialPort.Parity = Parity.None;
        _serialPort.StopBits = StopBits.One;
        _serialPort.DataBits = 8;
        _serialPort.Handshake = Handshake.None;
        _serialPort.ReadTimeout = 500;

        InitializeParameters();
    }

    void Start()
    {
        try
        {
            _serialPort.Open();
            InitializePTUConfig();
        }
        catch (System.Exception e)
        {
            Debug.LogError("串口打开失败: " + e.Message);
            _serialPort = null;
        }
    }

    void InitializePTUConfig()
    {
        int initPanCommand = (int)Math.Clamp(currPanAngle * panAngle2Command, minPanCommand, maxPanCommand);
        int initTiltCommand = (int)Math.Clamp(currTiltAngle * tiltAngle2Command, minTiltCommand, maxTiltCommand);
        string init_pp = "PP" + initPanCommand.ToString();
        string init_tp = "TP" + initTiltCommand.ToString();
        string init_ps = "PS4000";
        string init_ts = "TS4000";
        string init_pa = "PA2000";
        string init_ta = "TA2000";
        _serialPort.WriteLine(init_ps);
        _serialPort.WriteLine(init_ts);
        _serialPort.WriteLine(init_pa);
        _serialPort.WriteLine(init_ta);

        if (enableNeck)
        {
            _serialPort.WriteLine(init_pp);
            _serialPort.WriteLine(init_tp);
        }
    }

    void InitializeParameters()
    {
        float PR = 185.1429f;  // Acquired from serial command PR in Tera Term
        float TR = 46.2857f;
        panAngle2Command = (float)(3600f / PR);
        tiltAngle2Command = (float)(3600f / TR);
        panCommand2Angle = 1f / panAngle2Command;
        tiltCommand2Angle = 1f / tiltAngle2Command;

        maxPanCommand = 3100;
        minPanCommand = -3100;
        maxTiltCommand = 2360;
        minTiltCommand = -3630;
    }

    void Update() 
    {
        if (!enableNeck && _serialPort.IsOpen) 
        {
            AcquireCurrAngle();
        }
    }

    void AcquireCurrAngle()
    {
        _serialPort.WriteLine("PP");
        string data;
        data = _serialPort.ReadLine();
        ParseData(data);

        _serialPort.WriteLine("TP");
        data = _serialPort.ReadLine();
        ParseData(data);
    }

    void ParseData(string rawData)
    {
        //Debug.Log(rawData);

        string[] parts = rawData.Split(' ');
        string commandStr = parts[parts.Length - 1];  // e.g., PP1066* -> 1066

        if (int.TryParse(commandStr, out int command))
        {
            switch (rawData[0])
            {
                case 'P':
                    currPanAngle = command * panCommand2Angle;
                    //Debug.Log($"currPanAngle={currPanAngle}");
                    break;
                case 'T':
                    currTiltAngle = -command * tiltCommand2Angle;
                    //Debug.Log($"currTiltAngle={currTiltAngle}");
                    break;
            }
        }
    }

    // Call FixedUpdate 
    void FixedUpdate()
    {
        if (enableNeck && _serialPort.IsOpen)
        {
            (pan_command, tilt_command) = GetCommandfromHMDRotation();
            SendCommandviaSerialPort(pan_command, tilt_command);
            //AcquireCurrAngle();  // slow down the main process
        }
    }


    void CheckFilter()
    {
        freq_file = new StreamWriter("freq.txt");
        raw_file = new StreamWriter("raw" + ema_factor + ".txt");
        exp_file = new StreamWriter("exp" + ema_factor + ".txt");
    }


    void CloseFile()
    {
        freq_file.Close();
        raw_file.Close();
        exp_file.Close();
    }

    public (int p, int t) GetCommandfromHMDRotation()
    {
        //HMD_rotation = Quaternion.Slerp(HMD_rotation, rotation, 0.8f);
        HMD_rotation = centerCamera.transform.rotation;

        Vector3 eulerAngles = HMD_rotation.eulerAngles;
        float new_panAngle = eulerAngles.y;  // + human turn right, - human turn left
        float new_tiltAngle = eulerAngles.x;  //+ human turn down, - human turn up

        //Debug.Log(new_tiltAngle);
        // raw range is 0 to 360
        if (new_panAngle >= 180f)
        {
            new_panAngle = new_panAngle - 360f;
        }
        if (new_tiltAngle >= 180f)
        {
            new_tiltAngle = new_tiltAngle - 360f;
        }

        //Debug.LogError($"new_panAngle={new_tiltAngle}");
        // since it obeys left-hand rule, need to change the sign
        new_panAngle = -new_panAngle;  // + curi turn left, - curi turn right
        new_tiltAngle = -new_tiltAngle;  // + curi turn up, - curi turn down

        cachedEMApanAngle = (1 - ema_factor) * cachedEMApanAngle + ema_factor * new_panAngle;
        cachedEMAtiltAngle = (1 - ema_factor) * cachedEMAtiltAngle + ema_factor * new_tiltAngle;
        if (checkFilter)
        {
            raw_file.WriteLine(new_panAngle + " " + new_tiltAngle);
            exp_file.WriteLine(cachedEMApanAngle + " " + cachedEMAtiltAngle);
        }

        currPanAngle = cachedEMApanAngle;  // + neck frame turn left, - neck frame turn right
        currTiltAngle = -cachedEMAtiltAngle;  // + neck frame turn down, - neck frame turn up

        pan_command = (int)Math.Round(cachedEMApanAngle * panAngle2Command);

        tilt_command = (int)Math.Round(cachedEMAtiltAngle * tiltAngle2Command);


        pan_command = Math.Clamp(pan_command, minPanCommand, maxPanCommand);
        tilt_command = Math.Clamp(tilt_command, minTiltCommand, maxTiltCommand);

        return (pan_command, tilt_command);
    }


    public void SendCommandviaSerialPort(float p, float t)
    {
        string pc = "PP" + p.ToString();
        string tc = "TP" + t.ToString();
        _serialPort.WriteLine(pc);
        _serialPort.WriteLine(tc);
    }

    // Invoke when application is closed
    void OnApplicationQuit()
    {
        // 在这里执行退出前的操作，比如保存数据等
        Debug.Log("FlirE46Controller is quitting");

        if (checkFilter)
        {
            CloseFile();
        }
    }
}
