using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using Intel.RealSense;

public class RsBagRecorder : MonoBehaviour
{
    public string side;
    public ZedRecorder zedRecorder;


    private Config _configWithoutRecorde;
    private Config _configWithRecorde;



    private string taskRoot;
    private int episodeInd;
    private RsDevice rsDevice;
    private Pipeline pipeline;
    private string video_filename;
    private bool isRecording = false;


    // Start is called before the first frame update
    void Start()
    {
        if (zedRecorder == null)
        {
            Debug.LogError("ZedRecoder is not assigned for RsRecorder");
            return;
        }

        taskRoot = zedRecorder.TaskRoot;

        rsDevice = GetComponent<RsDevice>();

        if (rsDevice == null)
        {
            Debug.LogError("rsDevice not found!");
            return;
        }

        pipeline = rsDevice.pipeline;
        _configWithoutRecorde = rsDevice.config;
        _configWithRecorde = _configWithoutRecorde;
    }

    // Update is called once per frame
    void Update()
    {
        // ¿ªÊ¼Â¼ÖÆ
        //Debug.LogWarning(OVRInput.Get(OVRInput.Button.Two, OVRInput.Controller.RTouch));
        if (!isRecording && (OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch) || OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.LTouch)))
        {
            episodeInd = zedRecorder.EpisodeInd;
            Debug.LogError($"episode_{episodeInd}_rs_{side}.bag");
            video_filename = Path.Combine(taskRoot, $"episode_{episodeInd}_rs_{side}.bag");
            _configWithRecorde.EnableRecordToFile(video_filename);

            pipeline.Stop();
            if (pipeline.Start(_configWithRecorde) != null)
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
                pipeline.Stop();
                if (pipeline.Start(_configWithoutRecorde) != null)
                {
                    isRecording = false;
                    Debug.Log("Recording saved to: " + video_filename);
                }
                else
                {
                    Debug.LogError("Failed to stop recording!");
                }

            }
        }
    }
}
