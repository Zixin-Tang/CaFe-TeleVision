using System;
using System.IO;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using sl;

public class ZedRecorder : MonoBehaviour
{
    public string saveRoot = @"C:\zx\teleoperation\zmq\vr\assets\demonstrations"; // 保存路径
    public string taskName = "pick_and_place";
    public sl.SVO_COMPRESSION_MODE SVOOutputCompressionMode = sl.SVO_COMPRESSION_MODE.H264_BASED;

    /// <summary>
    /// SVO specific bitrate in KBits/s
    /// Default : 0 = internal bitrate
    /// </summary>
    public int SVOOutputBitrate = 0;
    /// <summary>
    /// SVO specific FPS
    /// Default : 0 = Camera FPS
    /// </summary>
    public int SVOOutputTargetFPS = 0;

    /// <summary>
    /// If input is streaming, then set to direct-dump into SVO file (false) or decoding/re-encoding (true).
    /// Recommended to leave at false to save an encoding session.
    /// </summary>
    public bool SVOOutputTranscodeStreaming = false;

    private string taskRoot;
    public string TaskRoot
    {
        get { return taskRoot; }
    }
    private int episodeInd = 0;

    public int EpisodeInd
    {
        get { return episodeInd; }
    }

    private ZEDManager zedManager;
    private string video_filename;
    public bool isRecording = false;
    //private RecordingParameters recordingParams;


    // Start is called before the first frame update
    void Start()
    {
        zedManager = GetComponent<ZEDManager>();
        if (zedManager == null)
        {
            Debug.LogError("ZEDManager not found!");
            return;
        }

        taskRoot = Path.Combine(saveRoot, taskName);
        if (!Directory.Exists(taskRoot))
        {
            Debug.LogError($"Task root directory {taskRoot} does not exist");
        }


        // 设置录制参数
        //recordingParams = new RecordingParameters
        //{
        //    video_filename = video_filename,
        //    compression_mode = sl.SVO_COMPRESSION_MODE.H264_BASED  // 或 H265/LOSSLESS
        //};
    }

    // Update is called once per frame
    void Update()
    {
        // 开始录制
        //Debug.LogWarning(OVRInput.Get(OVRInput.Button.Two, OVRInput.Controller.RTouch));
        if (!isRecording && OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch))
        {
            episodeInd = Directory.GetFiles(taskRoot, "*.svo2").Length;
            DateTime utcNow = DateTime.UtcNow;
            long unixTimestampMs = (long) (utcNow - new DateTime(1970, 1, 1)).TotalMilliseconds;
            video_filename = Path.Combine(taskRoot, $"episode_{episodeInd}_zed_{unixTimestampMs}.svo2");
            if (zedManager.zedCamera.EnableRecording(video_filename, SVOOutputCompressionMode, SVOOutputBitrate, SVOOutputTargetFPS, SVOOutputTranscodeStreaming) == sl.ERROR_CODE.SUCCESS)
            {
                isRecording = true;
                Debug.Log("Recording started: " + video_filename);
            }
            else
            {
                Debug.LogError("Failed to start recording!");
            }
        }
        else
        {
            if (isRecording && (OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch) || OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.LTouch)))
            {
                zedManager.zedCamera.DisableRecording();
                isRecording = false;
                Debug.Log("Recording saved to: " + video_filename);
            }
        }
    }
}
