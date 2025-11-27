using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class FloatingHandView : MonoBehaviour
{

    public FlirE46Controller neckController;
    public ArmZMQClient armClient;

    [Header("Hand View Settings")]
    public GameObject leftHandFrame;
    public GameObject rightHandFrame;
    public float handViewWidthScale = 0.1f;
    public Vector3 leftFloatingBias = new Vector3(0, 0, 0);
    public Vector3 rightFloatingBias = new Vector3(0, 0, 0);
    public ButtonVisualHandViewAdapter adapter;

    [Header("Eye View Settings")]
    public ZEDManager zedManager;
    public GameObject leftEyeAnchor;
    public GameObject rightEyeAnchor;
    public Camera leftEyeCamera;
    public Camera rightEyeCamera;
    public GameObject leftEyeFrame;
    public GameObject rightEyeFrame;


    private float handQuadBaseline = 0f;
    private float currPanAngle, currTiltAngle;
    private float heightScale;
    private Vector3 targetLocalScale;
    private Vector3 targetLeftLocalPosition, targetRightLocalPosition;

    private Matrix4x4 EyeCenterBase2NeckBase_Real = Matrix4x4.Translate(new Vector3(0.084f, 0f, 0.1655f));
    private Matrix4x4 T_NeckBase2TorsoEnd_Real = Matrix4x4.Translate(new Vector3(0.01466f, 0f, 0.3655f));
    private Matrix4x4 T_EyeCenterBase2TorsoEnd_Real;

    private Matrix4x4 T_EyeCenter2TorsoEnd_Real;  // Real obeys right-hand rule
    private Matrix4x4 T_EyeCenter2EyeCenterBase;
    //private Matrix4x4 T_ZedCenter2EyeCenter = (Matrix4x4.Rotate(Quaternion.Euler(new Vector3(-90f, 0f, -90f))) * Matrix4x4.Rotate(Quaternion.Euler(new Vector3(0f, 0f, -180f))));
    private Matrix4x4 T_ZedCenter2EyeCenter = Matrix4x4.Rotate(Quaternion.Euler(new Vector3(0f, 0f, 0f)));
    private Matrix4x4 T_ZedCenter2TorsoEnd_Virtual;


    // Start is called before the first frame update
    void Start()
    {
        handQuadBaseline = zedManager.zedCamera.Baseline * leftEyeFrame.transform.localScale.x / leftHandFrame.transform.localScale.x;
        heightScale = handViewWidthScale * 480f / 640f;
        targetLocalScale = new Vector3(handViewWidthScale, heightScale, 1f);
        T_EyeCenterBase2TorsoEnd_Real = T_NeckBase2TorsoEnd_Real * EyeCenterBase2NeckBase_Real;

        T_ZedCenter2EyeCenter.m00 = 0; T_ZedCenter2EyeCenter.m01 = 0; T_ZedCenter2EyeCenter.m02 = 1;
        T_ZedCenter2EyeCenter.m10 = -1; T_ZedCenter2EyeCenter.m11 = 0; T_ZedCenter2EyeCenter.m12 = 0;
        T_ZedCenter2EyeCenter.m20 = 0; T_ZedCenter2EyeCenter.m21 = 1; T_ZedCenter2EyeCenter.m22 = 0;
        //leftHandFrame.transform.SetAsLastSibling();
        //rightHandFrame.transform.SetAsLastSibling();

    }

    // Update is called once per frame
    void Update()
    {
        if (adapter.leftVis || adapter.rightVis)
        {
            AcquireTargetPosition();
            SetHandViewTransform();
        }
    }

    //void LateUpdate()
    //{

    //    leftHandFrame.GetComponent<Renderer>().material.renderQueue = 4001;
    //    rightHandFrame.GetComponent<Renderer>().material.renderQueue = 4002;
    //}


    void AcquireTargetPosition()
    {
        // defined in real neck frame (right-hand rule)
        float panAngle_Real = neckController.currPanAngle;
        float tiltAngle_Real = neckController.currTiltAngle;

        // Matrix4x4.Rotate(Quaternion.Euler(new Vector3(x,y,z))) defined in right-hand rule and obeys intrinsic orientation order Z-Y-X
        T_EyeCenter2EyeCenterBase = Matrix4x4.Rotate(Quaternion.Euler(new Vector3(0, tiltAngle_Real, panAngle_Real)));
        T_EyeCenter2TorsoEnd_Real = T_EyeCenterBase2TorsoEnd_Real * T_EyeCenter2EyeCenterBase;

        T_ZedCenter2TorsoEnd_Virtual = T_EyeCenter2TorsoEnd_Real * T_ZedCenter2EyeCenter;

        //Debug.LogError($"{T_ZedCenter2EyeCenter}");

        if (adapter.leftVis)
        {
            //Vector3 p_LeftFlange2TorsoEnd = armClient.p_LeftFlange2TorsoEnd;
            //p_LeftFlange2TorsoEnd[0] += leftFloatingBias[0];
            //p_LeftFlange2TorsoEnd[2] += leftFloatingBias[1];
            Vector3 p_LeftFlange2ZedCenter = T_ZedCenter2TorsoEnd_Virtual.inverse.MultiplyPoint(armClient.p_LeftFlange2TorsoEnd + leftFloatingBias);
            //Vector3 p_LeftFlange2ZedCenter = T_EyeCenter2TorsoEnd_Real.inverse.MultiplyPoint(armClient.p_LeftFlange2TorsoEnd);
            //Debug.LogError($"--{armClient.p_LeftFlange2TorsoEnd}");
            //Debug.LogError($"{p_LeftFlange2ZedCenter}");

            //Debug.LogError($"right{armClient.p_LeftFlange2TorsoEnd}");

            if (IsVisibleOnQuad(leftEyeAnchor, leftEyeCamera, p_LeftFlange2ZedCenter, leftEyeFrame.transform))
            {
                targetLeftLocalPosition = GetLocalPosition(p_LeftFlange2ZedCenter, leftEyeFrame.transform.localPosition.z - 0.02f);
            }
            else
            {
                targetLeftLocalPosition = new Vector3(0, 0, 10000);
            }
        }


        if (adapter.rightVis)
        {
            //Debug.LogError($"right{armClient.p_RightFlange2TorsoEnd}");
            //Vector3 p_RightFlange2TorsoEnd = armClient.p_RightFlange2TorsoEnd;
            //p_RightFlange2TorsoEnd[0] += rightFloatingBias[0];
            //p_RightFlange2TorsoEnd[2] += rightFloatingBias[1];
            Vector3 p_RightFlange2ZedCenter = T_ZedCenter2TorsoEnd_Virtual.inverse.MultiplyPoint(armClient.p_RightFlange2TorsoEnd + rightFloatingBias);
            if (IsVisibleOnQuad(rightEyeAnchor, rightEyeCamera, p_RightFlange2ZedCenter, rightEyeFrame.transform))
            {
                targetRightLocalPosition = GetLocalPosition(p_RightFlange2ZedCenter, rightEyeFrame.transform.localPosition.z - 0.02f);
            }
            else
            {
                targetRightLocalPosition = new Vector3(0, 0, 10000);
            }
        }
    }



    Vector3 GetLocalPosition(Vector3 pSource, float zTarget)
    {
        float ratio = zTarget / pSource[2];
        return new Vector3(
            pSource[0] * ratio,
            pSource[1] * ratio,
            zTarget
        );
    }

    bool IsVisibleOnQuad(GameObject anchor, Camera camera, Vector3 pSource, Transform quadTransform)
    {
        // 世界空间 → 摄像机视图空间
        Vector3 viewPos = camera.worldToCameraMatrix.MultiplyPoint(
            anchor.transform.TransformPoint(pSource)
        );

        // 视图空间 → 裁剪空间
        Vector4 clipPos_ = camera.projectionMatrix * new Vector4(viewPos.x, viewPos.y, viewPos.z, 1);
        Vector3 clipPos = new Vector3(clipPos_.x, clipPos_.y, clipPos_.z) / clipPos_.w;

        //Debug.LogError(clipPos);


        //Debug.LogError(clipPos);
        return Mathf.Abs(clipPos.x) <= 1 &&
                  Mathf.Abs(clipPos.y) <= 1 &&
                  clipPos.z > 0; // 在摄像机前方

    }

    void SetHandViewTransform()
    {
        if (adapter.leftVis)
        {
            leftHandFrame.transform.localPosition = targetLeftLocalPosition;
            leftHandFrame.transform.localRotation = leftEyeFrame.transform.localRotation;
            leftHandFrame.transform.localScale = targetLocalScale;
        }

        if (adapter.rightVis)
        {
            rightHandFrame.transform.localPosition = targetRightLocalPosition;
            rightHandFrame.transform.localRotation = rightEyeFrame.transform.localRotation;
            rightHandFrame.transform.localScale = targetLocalScale;

        }
    }


}
