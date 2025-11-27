using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class BinocularButtonVisualHandViewAdapter : MonoBehaviour
{
    public bool enableAdapter = true;

    public GameObject leftHandFrameInLeftEye;
    public GameObject leftHandFrameInRightEye;
    public GameObject rightHandFrameInLeftEye;
    public GameObject rightHandFrameInRightEye;
    public bool leftVis = false;
    public bool rightVis = false;

    private Renderer leftQuadRendererInLeftEye;
    private Renderer leftQuadRendererInRightEye;
    private Renderer rightQuadRendererInLeftEye;
    private Renderer rightQuadRendererInRightEye;

    private bool leftTriggerHistory = false;
    private bool rightTriggerHistory = false;





    void Start()
    {
        leftQuadRendererInLeftEye = leftHandFrameInLeftEye.GetComponent<Renderer>();
        leftQuadRendererInRightEye = leftHandFrameInRightEye.GetComponent<Renderer>();
        rightQuadRendererInLeftEye = rightHandFrameInLeftEye.GetComponent<Renderer>();
        rightQuadRendererInRightEye = rightHandFrameInRightEye.GetComponent<Renderer>();
        if (leftQuadRendererInLeftEye == null && leftQuadRendererInRightEye == null && rightQuadRendererInLeftEye == null && rightQuadRendererInRightEye == null)
        {
            enableAdapter = false;
            Debug.LogWarning("Enable ButtonVisualHandViewAdapter failed");
        }
        if (!enableAdapter)
        {
            leftVis = true;
            rightVis = true;
        }
    }

    
    // Update is called once per frame
    void Update()
    {
        if (enableAdapter)
        {
            bool leftButtonXTrigger = OVRInput.Get(OVRInput.Button.One, OVRInput.Controller.LTouch);
            if (!leftTriggerHistory && leftButtonXTrigger)
            {
                leftVis = !leftVis;
                leftTriggerHistory = true;
            }
            else
            {
                leftTriggerHistory = leftButtonXTrigger;
            }

            bool rightButtonATrigger = OVRInput.Get(OVRInput.RawButton.A, OVRInput.Controller.RTouch);
            if (!rightTriggerHistory && rightButtonATrigger)
            {
                rightVis = !rightVis;
                rightTriggerHistory = true;
            }
            else
            {
                rightTriggerHistory = rightButtonATrigger;
            }

            leftQuadRendererInLeftEye.enabled = leftVis;
            leftQuadRendererInRightEye.enabled = leftVis;
            rightQuadRendererInLeftEye.enabled = rightVis;
            rightQuadRendererInRightEye.enabled = rightVis;
        }
    }

}
