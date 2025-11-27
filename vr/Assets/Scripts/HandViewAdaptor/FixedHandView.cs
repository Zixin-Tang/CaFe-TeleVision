using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class FixedHandView : MonoBehaviour
{
    public bool enableAdapter = true;
    public GameObject leftEyeFrame;
    public GameObject rightEyeFrame;

    public GameObject leftHandFrame;
    public GameObject rightHandFrame;

    public float widthScale = 0.1f;


    private Renderer leftQuadRenderer;
    private Renderer rightQuadRenderer;

    private bool leftTriggerHistory = false;
    private bool rightTriggerHistory = false;
    private bool leftvis = false;
    private bool rightvis = false;
    private float heightScale;

    // Start is called before the first frame update
    void Start()
    {
        heightScale = 480f / 640f * widthScale;

        if (leftEyeFrame != null && leftHandFrame != null)
        {
            Vector3 leftPosition = leftEyeFrame.transform.localPosition;

            leftPosition.y += (leftEyeFrame.transform.localScale[1] - heightScale) / 2f;
            leftPosition.z -= 0.01f;
            leftHandFrame.transform.localPosition = leftPosition;

            leftHandFrame.transform.localRotation = leftEyeFrame.transform.localRotation;
            leftHandFrame.transform.localScale = new Vector3(widthScale, heightScale, leftHandFrame.transform.localScale.z);
        }
        if (rightEyeFrame != null && rightHandFrame != null)
        {
            Vector3 rightPosition = rightEyeFrame.transform.localPosition;

            rightPosition.y += (rightEyeFrame.transform.localScale[1] - heightScale) / 2f;
            rightPosition.z -= 0.01f;
            rightHandFrame.transform.localPosition = rightPosition;


            rightHandFrame.transform.localRotation = rightEyeFrame.transform.localRotation;
            rightHandFrame.transform.localScale = new Vector3(widthScale, heightScale, rightHandFrame.transform.localScale.z);
        }

        if (leftHandFrame != null)
        {
            leftQuadRenderer = leftHandFrame.GetComponent<Renderer>();
        }

        if (rightHandFrame != null)
        {
            rightQuadRenderer = rightHandFrame.GetComponent<Renderer>();
        }
    }

    // Update is called once per frame
    void Update()
    {
        if (leftEyeFrame != null && leftHandFrame != null)
        {
            Vector3 leftPosition = leftEyeFrame.transform.localPosition;

            leftPosition.y += (leftEyeFrame.transform.localScale[1] - heightScale) / 2f;
            leftPosition.z -= 0.01f;
            leftHandFrame.transform.localPosition = leftPosition;

            leftHandFrame.transform.localRotation = leftEyeFrame.transform.localRotation;
            leftHandFrame.transform.localScale = new Vector3(widthScale, heightScale, leftHandFrame.transform.localScale.z);
        }
        if (rightEyeFrame != null && rightHandFrame != null)
        {
            Vector3 rightPosition = rightEyeFrame.transform.localPosition;

            rightPosition.y += (rightEyeFrame.transform.localScale[1] - heightScale) / 2f;
            rightPosition.z -= 0.01f;
            rightHandFrame.transform.localPosition = rightPosition;


            rightHandFrame.transform.localRotation = rightEyeFrame.transform.localRotation;
        }

        if (enableAdapter)
        {
            bool leftButtonXTrigger = OVRInput.Get(OVRInput.Button.One, OVRInput.Controller.LTouch);
            if (!leftTriggerHistory && leftButtonXTrigger)
            {
                leftvis = !leftvis;
                leftTriggerHistory = true;
            }
            else
            {
                leftTriggerHistory = leftButtonXTrigger;
            }

            bool rightButtonATrigger = OVRInput.Get(OVRInput.RawButton.A, OVRInput.Controller.RTouch);
            if (!rightTriggerHistory && rightButtonATrigger)
            {
                rightvis = !rightvis;
                rightTriggerHistory = true;
            }
            else
            {
                rightTriggerHistory = rightButtonATrigger;
            }

            leftQuadRenderer.enabled = leftvis;
            rightQuadRenderer.enabled = rightvis;
        }
    }

}
