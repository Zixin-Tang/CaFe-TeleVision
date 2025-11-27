using System;
using System.Threading;
using System.IO;
using UnityEngine;
using Intel.RealSense;
using System.Collections;
using System.Linq;
using System.Diagnostics;   // 用于调用外部 FFmpeg

/// <summary>
/// Manages streaming using a RealSense Device
/// </summary>
[HelpURL("https://github.com/IntelRealSense/librealsense/tree/master/wrappers/unity")]
public class FFmpegRsDevice : RsFrameProvider
{

    public string side;
    public string saveRoot = @"C:\zx\teleoperation\zmq\vr\assets\demonstrations"; // 保存路径
    public string taskName = "pick_and_place";

    private Process _ffmpegProcess;
    private string taskRoot;
    private int episodeInd;
    private string video_filename;
    private bool isRecording = false;


    /// <summary>
    /// The parallelism mode of the module
    /// </summary>
    public enum ProcessMode
    {
        Multithread,
        UnityThread,
    }

    // public static RsDevice Instance { get; private set; }

    /// <summary>
    /// Threading mode of operation, Multithread or UnityThread
    /// </summary>
    [Tooltip("Threading mode of operation, Multithreads or Unitythread")]
    public ProcessMode processMode;

    // public bool Streaming { get; private set; }

    /// <summary>
    /// Notifies upon streaming start
    /// </summary>
    public override event Action<PipelineProfile> OnStart;

    /// <summary>
    /// Notifies when streaming has stopped
    /// </summary>
    public override event Action OnStop;

    /// <summary>
    /// Fired when a new frame is available
    /// </summary>
    public override event Action<Frame> OnNewSample;

    /// <summary>
    /// User configuration
    /// </summary>
    public RsConfiguration DeviceConfiguration = new RsConfiguration
    {
        mode = RsConfiguration.Mode.Live,
        RequestedSerialNumber = string.Empty,
        Profiles = new RsVideoStreamRequest[] {
            //new RsVideoStreamRequest {Stream = Stream.Depth, StreamIndex = -1, Width = 640, Height = 480, Format = Format.Z16 , Framerate = 30 },
            //new RsVideoStreamRequest {Stream = Stream.Infrared, StreamIndex = -1, Width = 640, Height = 480, Format = Format.Y8 , Framerate = 30 },
            new RsVideoStreamRequest {Stream = Intel.RealSense.Stream.Color, StreamIndex = -1, Width = 640, Height = 480, Format = Format.Rgb8 , Framerate = 30 }
        }
    };

    private Thread worker;
    private readonly AutoResetEvent stopEvent = new AutoResetEvent(false);
    private Pipeline m_pipeline;
    public Pipeline pipeline
    {
        get { return m_pipeline; }
    }
    private Config cfg;
    public Config config
    {
        get { return cfg; }
    }

    void OnEnable()
    {
        m_pipeline = new Pipeline();

        //using (var cfg = DeviceConfiguration.ToPipelineConfig())
        //    ActiveProfile = m_pipeline.Start(cfg);
        cfg = DeviceConfiguration.ToPipelineConfig();
        ActiveProfile = m_pipeline.Start(cfg);


        DeviceConfiguration.Profiles = ActiveProfile.Streams.Select(RsVideoStreamRequest.FromProfile).ToArray();

        if (processMode == ProcessMode.Multithread)
        {
            stopEvent.Reset();
            worker = new Thread(WaitForFrames);
            worker.IsBackground = true;
            worker.Start();
        }

        StartCoroutine(WaitAndStart());
    }

    // Start is called before the first frame update
    void Start()
    {
        taskRoot = Path.Combine(saveRoot, taskName);
        if (!Directory.Exists(taskRoot))
        {
            UnityEngine.Debug.LogError($"Task root directory {taskRoot} does not exist");
        }
    }



    // 开始/停止录制
    public void ToggleRecording()
    {
        isRecording = !isRecording;

        if (isRecording)
        {

            episodeInd = Directory.GetFiles(taskRoot, $"*rs_{side}*.mp4").Length;
            DateTime utcNow = DateTime.UtcNow;
            long unixTimestampMs = (long)(utcNow - new DateTime(1970, 1, 1)).TotalMilliseconds;
            video_filename = Path.Combine(taskRoot, $"episode_{episodeInd}_rs_{side}_{unixTimestampMs}.mp4");
            StartFFmpegRecording();
        }
        else
        {
            StopFFmpegRecording();
        }
    }

    IEnumerator WaitAndStart()
    {
        yield return new WaitForEndOfFrame();
        Streaming = true;
        if (OnStart != null)
            OnStart(ActiveProfile);
    }

    void OnDisable()
    {
        OnNewSample = null;
        // OnNewSampleSet = null;

        if (worker != null)
        {
            stopEvent.Set();
            worker.Join();
        }

        if (Streaming && OnStop != null)
            OnStop();

        if (ActiveProfile != null)
        {
            ActiveProfile.Dispose();
            ActiveProfile = null;
        }

        if (m_pipeline != null)
        {
            // if (Streaming)
            // m_pipeline.Stop();
            m_pipeline.Dispose();
            m_pipeline = null;
        }

        Streaming = false;
    }

    void OnDestroy()
    {
        // OnStart = null;
        OnStop = null;

        if (ActiveProfile != null)
        {
            ActiveProfile.Dispose();
            ActiveProfile = null;
        }

        if (m_pipeline != null)
        {
            m_pipeline.Dispose();
            m_pipeline = null;
        }
    }

    private void RaiseSampleEvent(Frame frame)
    {
        var onNewSample = OnNewSample;
        if (onNewSample != null)
        {
            onNewSample(frame);
        }
    }

    /// <summary>
    /// Worker Thread for multithreaded operations
    /// </summary>
    void WaitForFrames()
    {
        while (!stopEvent.WaitOne(0))
        {
            try
            {
                using (var frames = m_pipeline.WaitForFrames())
                {
                    var colorFrame = frames.ColorFrame;
                    byte[] frameData = new byte[colorFrame.Stride * colorFrame.Height];
                    colorFrame.CopyTo(frameData);

                    // 写入 FFmpeg 管道
                    if (_ffmpegProcess != null && !_ffmpegProcess.HasExited)
                    {
                        _ffmpegProcess.StandardInput.BaseStream.Write(frameData, 0, frameData.Length);
                    }
                    RaiseSampleEvent(frames);
                }


            }
            catch (Exception e)
            {
                UnityEngine.Debug.LogWarning("Failed to receive frame from realsense");
            }
        }
    }
    void Update()
    {
        if (!Streaming)
            return;

        if (processMode != ProcessMode.UnityThread)
            return;

        FrameSet frames;
        if (m_pipeline.PollForFrames(out frames))
        {
            using (frames)
                RaiseSampleEvent(frames);
        }
    }


    private void StartFFmpegRecording()
    {
        // FFmpeg 命令行参数（H.264 编码，中等质量）
        string ffmpegArgs = $"-y -f rawvideo -pixel_format rgb24 -video_size 640x480 -framerate 30 -i - " +
                            $"-c:v libx264 -preset medium -crf 23 -pix_fmt yuv420p \"{video_filename}\"";

        _ffmpegProcess = new Process();
        _ffmpegProcess.StartInfo.FileName = "ffmpeg";
        _ffmpegProcess.StartInfo.Arguments = ffmpegArgs;
        _ffmpegProcess.StartInfo.UseShellExecute = false;
        _ffmpegProcess.StartInfo.RedirectStandardInput = true;
        _ffmpegProcess.StartInfo.CreateNoWindow = true;
        _ffmpegProcess.Start();
    }

    private void StopFFmpegRecording()
    {
        if (_ffmpegProcess != null && !_ffmpegProcess.HasExited)
        {
            _ffmpegProcess.StandardInput.Close();
            _ffmpegProcess.WaitForExit(2000);
            _ffmpegProcess.Close();
            _ffmpegProcess = null;
        }
    }

}
