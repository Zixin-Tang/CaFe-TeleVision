using System.Collections;
using System.Collections.Generic;
using System.Diagnostics; 
using System.IO;
using UnityEngine;
using Intel.RealSense;

public class RsFFmpegRecorder : MonoBehaviour
{
    public FFmpegRsDevice rsDevice;
    private bool isRecording = false;

    // Update is called once per frame
    void Update()
    {
        // ¿ªÊ¼Â¼ÖÆ
        //Debug.LogWarning(OVRInput.Get(OVRInput.Button.Two, OVRInput.Controller.RTouch));
        if (!isRecording && OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch))
        {
            isRecording = true;
            rsDevice.ToggleRecording();
        }
        else
        {
            if (isRecording && (OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.RTouch) || OVRInput.GetDown(OVRInput.Button.Two, OVRInput.Controller.LTouch)))
            {
                isRecording = false;
                rsDevice.ToggleRecording();
            }
        }
    }


}
