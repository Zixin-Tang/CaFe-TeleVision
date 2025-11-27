using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class ButtonVisualHandViewAdapter : MonoBehaviour
{
    public bool enableAdapter = true;

    public GameObject leftHandFrame;
    public GameObject rightHandFrame;
    public bool leftVis = false;
    public bool rightVis = false;

    private Renderer leftQuadRenderer;
    private Renderer rightQuadRenderer;

    private bool leftTriggerHistory = false;
    private bool rightTriggerHistory = false;





    void Start()
    {
        leftQuadRenderer = leftHandFrame.GetComponent<Renderer>();
        rightQuadRenderer = rightHandFrame.GetComponent<Renderer>();
        if (leftQuadRenderer == null && rightQuadRenderer == null)
        {
            enableAdapter = false;
            Debug.LogWarning("Enable ButtonVisualHandViewAdapter failed");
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

            leftQuadRenderer.enabled = leftVis;
            rightQuadRenderer.enabled = rightVis;
        }
    }

}
