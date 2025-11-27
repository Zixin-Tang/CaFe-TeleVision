using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class TactileVisualHandViewAdapter : MonoBehaviour
{
    public bool enableAdapter = true;
    public TactileZMQClient tactileZMQ;
    public GameObject leftEyeFrame;
    public GameObject rightEyeFrame;

    public GameObject leftHandFrame;
    public GameObject rightHandFrame;


    private Renderer leftQuadRenderer;
    private Renderer rightQuadRenderer;
    private bool leftVis = false;
    private bool rightVis = false;

    // Start is called before the first frame update
    void Start()
    {

        if (leftEyeFrame != null && leftHandFrame != null)
        {
            Vector3 leftPosition = leftEyeFrame.transform.position;
            leftPosition.x += 0.02f;
            leftPosition.z -= 0.05f;
            leftHandFrame.transform.position = leftPosition;

            Vector3 leftScale = leftEyeFrame.transform.localScale;
            leftScale.y *= 0.2f;
            leftScale.x = leftScale.y * 16f /9f;
            leftHandFrame.transform.localScale = leftScale;
        }
        if (rightEyeFrame != null && rightHandFrame != null)
        {
            Vector3 rightPosition = rightEyeFrame.transform.position;
            rightPosition.x -= 0.02f;
            rightPosition.z -= 0.05f;
            rightHandFrame.transform.position = rightPosition;


            Vector3 rightScale = rightEyeFrame.transform.localScale;
            rightScale.y *= 0.2f;
            rightScale.x = rightScale.y * 16f / 9f;
            rightHandFrame.transform.localScale = rightScale;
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
            leftHandFrame.transform.rotation = leftEyeFrame.transform.rotation;
        }
        if (rightEyeFrame != null && rightHandFrame != null)
        {
            rightHandFrame.transform.rotation = rightEyeFrame.transform.rotation;
        }
        if (enableAdapter)
        {
            if (tactileZMQ != null)
            {
                leftVis = tactileZMQ.LeftVis;
                rightVis = tactileZMQ.RightVis;
            }

            leftQuadRenderer.enabled = leftVis;
            rightQuadRenderer.enabled = rightVis;
        }

    }

}
