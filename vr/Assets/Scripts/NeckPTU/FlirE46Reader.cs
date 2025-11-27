using System.Collections;
using System.Collections.Generic;
using System;
using System.IO;
using System.IO.Ports;
using UnityEngine;

public class FlirE46Reader : MonoBehaviour
{
    // the pose of this camera is related to the IMU pose of HMD
    public Camera centerCamera;
    private Quaternion HMD_rotation = Quaternion.identity;

    public string portName = "COM3"; // 根据实际串口修改
    public int baudRate = 9600;    // E46常用波特率
    private SerialPort _serialPort;

    private int maxPanCommand = 3100;
    private int minPanCommand = -3100;
    private int maxTiltCommand = 2350;
    private int minTiltCommand = -3600;
    private int maxPanAngle = 159;
    private int minPanAngle = -159;
    private int maxTiltAngle = 31;
    private int minTiltAngle = -47;
    private float panAngle = 0f, tiltAngle = 0f;
    private int pan_command, tilt_command;
    public float ema_factor = 0.1f;

    public int panSerialCommand
    {
        get { return pan_command; }
    }

    public int tiltSerialCommand
    {
        get { return tilt_command; }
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

    // Call FixedUpdate
    void FixedUpdate()
    {

        //step = Time.deltaTime;
        //Debug.Log(step + "  " + 1 / step);
        //freq_file.WriteLine(1 / step);
        (pan_command, tilt_command) = GetCommandfromHMDRotation();
        SendCommandviaSerialPort(pan_command, tilt_command);
    }

    void InitializePTUConfig()
    {
        string init_pp = "PP0";
        string init_tp = "TP0";
        string init_ps = "PS4000";
        string init_ts = "TS4000";
        string init_pa = "PA2000";
        string init_ta = "TA2000";
        _serialPort.WriteLine(init_ps);
        _serialPort.WriteLine(init_ts);
        _serialPort.WriteLine(init_pa);
        _serialPort.WriteLine(init_ta);
        _serialPort.WriteLine(init_pp);
        _serialPort.WriteLine(init_tp);

    }

    public void CheckFilter()
    {
        freq_file = new StreamWriter("freq.txt");
        raw_file = new StreamWriter("raw" + ema_factor + ".txt");
        exp_file = new StreamWriter("exp" + ema_factor + ".txt");
    }


    public void CloseFile()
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
        float new_panAngle = eulerAngles.y;
        float new_tiltAngle = eulerAngles.x;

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
        // since it obeys left-hand rule, need to change the sign
        new_panAngle = -new_panAngle;
        new_tiltAngle = -new_tiltAngle;

        panAngle = (1 - ema_factor) * panAngle + ema_factor * new_panAngle;
        tiltAngle = (1 - ema_factor) * tiltAngle + ema_factor * new_tiltAngle;
        if (checkFilter)
        {
            raw_file.WriteLine(new_panAngle + " " + new_tiltAngle);
            exp_file.WriteLine(panAngle + " " + tiltAngle);
        }

        //Debug.Log(panAngle + "   " + tiltAngle);

        if (panAngle > 0)
        {
            pan_command = (int)Math.Round(Mathf.Min(panAngle / maxPanAngle, 1f) * maxPanCommand);
        }
        else
        {

            pan_command = (int)Math.Round(Mathf.Min(panAngle / minPanAngle, 1f) * minPanCommand);
        }

        if (tiltAngle > 0)
        {
            tilt_command = (int)Math.Round(Mathf.Min(tiltAngle / maxTiltAngle, 1f) * maxTiltCommand);
        }
        else
        {

            tilt_command = (int)Math.Round(Mathf.Min(tiltAngle / minTiltAngle, 1f) * minTiltCommand);
        }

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