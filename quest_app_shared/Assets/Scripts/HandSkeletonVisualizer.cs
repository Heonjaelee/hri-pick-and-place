// HandSkeletonVisualizer.cs
// OVRSkeleton 의 모든 본을 구(joint) + 선(bone)으로 실시간 렌더링한다.
// 에디터 Scene 뷰뿐 아니라 실제 헤드셋 빌드에서도 보인다.
//
// 왜 필요한가
//  - skeleton.Bones 가 채워져도 Transform 이 엉뚱한 곳(원점, 다른 손)을 가리킬 수 있다.
//  - 손가락 굽힘 판정이 틀렸을 때, 판정 로직 문제인지 트래킹 입력 문제인지
//    이 시각화 없이는 구분이 불가능하다.
//
// 사용법
//  1) OVRSkeleton 이 붙은 오브젝트(또는 아무 오브젝트)에 이 스크립트 추가
//  2) skeleton (필수) 연결
//  3) 실행. Console 에 본 목록 덤프가 남고, 손 위에 스켈레톤이 겹쳐 그려진다.
//
// 이 스크립트는 어떤 분류기에도 의존하지 않는다 — "트래킹이 손을 제대로
// 따라오는가" 하나만 답한다. 손가락은 고정된 색상으로만 구분해서 그린다.
// 흰색 = 손목/중수골 등 손가락에 속하지 않는 본

using System.Collections.Generic;
using UnityEngine;

public class HandSkeletonVisualizer : MonoBehaviour
{
    [Header("References")]
    public OVRSkeleton skeleton;

    [Header("Appearance")]
    public float jointRadius = 0.006f;
    public float boneWidth = 0.0035f;
    [Tooltip("비워두면 런타임에 기본 머티리얼을 복제해서 쓴다")]
    public Material overrideMaterial;

    [Header("Options")]
    public bool drawJoints = true;
    public bool drawBones = true;
    [Tooltip("본이 원점(0,0,0)에 있으면 빨갛게 크게 표시 — 캐시 실패 감지용")]
    public bool highlightInvalidBones = true;

    // finger index: 0=thumb .. 4=pinky, -1=기타
    static readonly Dictionary<OVRSkeleton.BoneId, int> FingerOf = new Dictionary<OVRSkeleton.BoneId, int>
    {
        { OVRSkeleton.BoneId.Hand_Thumb0, 0 }, { OVRSkeleton.BoneId.Hand_Thumb1, 0 },
        { OVRSkeleton.BoneId.Hand_Thumb2, 0 }, { OVRSkeleton.BoneId.Hand_Thumb3, 0 },
        { OVRSkeleton.BoneId.Hand_ThumbTip, 0 },

        { OVRSkeleton.BoneId.Hand_Index1, 1 }, { OVRSkeleton.BoneId.Hand_Index2, 1 },
        { OVRSkeleton.BoneId.Hand_Index3, 1 }, { OVRSkeleton.BoneId.Hand_IndexTip, 1 },

        { OVRSkeleton.BoneId.Hand_Middle1, 2 }, { OVRSkeleton.BoneId.Hand_Middle2, 2 },
        { OVRSkeleton.BoneId.Hand_Middle3, 2 }, { OVRSkeleton.BoneId.Hand_MiddleTip, 2 },

        { OVRSkeleton.BoneId.Hand_Ring1, 3 }, { OVRSkeleton.BoneId.Hand_Ring2, 3 },
        { OVRSkeleton.BoneId.Hand_Ring3, 3 }, { OVRSkeleton.BoneId.Hand_RingTip, 3 },

        { OVRSkeleton.BoneId.Hand_Pinky0, 4 }, { OVRSkeleton.BoneId.Hand_Pinky1, 4 },
        { OVRSkeleton.BoneId.Hand_Pinky2, 4 }, { OVRSkeleton.BoneId.Hand_Pinky3, 4 },
        { OVRSkeleton.BoneId.Hand_PinkyTip, 4 },
    };

    static readonly Color[] FingerColors =
    {
        new Color(1.0f, 0.55f, 0.15f), // thumb  주황
        new Color(0.25f, 0.8f, 1.0f),  // index  하늘
        new Color(0.45f, 1.0f, 0.45f), // middle 연두
        new Color(1.0f, 0.85f, 0.25f), // ring   노랑
        new Color(1.0f, 0.4f, 0.75f),  // pinky  분홍
    };

    Transform _root;
    readonly List<Renderer> _joints = new List<Renderer>();
    readonly List<LineRenderer> _bonesLR = new List<LineRenderer>();
    MaterialPropertyBlock _mpb;
    Material _mat;
    bool _built;

    void OnDisable() { Teardown(); }

    void LateUpdate()
    {
        if (skeleton == null || !skeleton.IsInitialized || skeleton.Bones == null || skeleton.Bones.Count == 0)
        {
            SetActive(false);
            return;
        }

        if (!_built) Build();
        SetActive(skeleton.IsDataValid);
        if (!skeleton.IsDataValid) return;

        var bones = skeleton.Bones;
        for (int i = 0; i < bones.Count && i < _joints.Count; i++)
        {
            var b = bones[i];
            Transform t = b != null ? b.Transform : null;
            Vector3 p = t != null ? t.position : Vector3.zero;
            bool invalid = t == null || p.sqrMagnitude < 1e-8f;

            Color c = ColorFor(b);
            float r = jointRadius;
            if (invalid && highlightInvalidBones) { c = Color.red; r = jointRadius * 3f; }

            var jr = _joints[i];
            jr.transform.position = p;
            jr.transform.localScale = Vector3.one * (r * 2f);
            Tint(jr, c);

            if (drawBones && i < _bonesLR.Count)
            {
                var lr = _bonesLR[i];
                int pi = b != null ? b.ParentBoneIndex : -1;
                bool hasParent = pi >= 0 && pi < bones.Count && bones[pi] != null && bones[pi].Transform != null;
                lr.enabled = hasParent && !invalid;
                if (lr.enabled)
                {
                    lr.SetPosition(0, bones[pi].Transform.position);
                    lr.SetPosition(1, p);
                    lr.startColor = lr.endColor = c;
                }
            }
        }
    }

    Color ColorFor(OVRBone b)
    {
        if (b == null) return Color.white;
        if (!FingerOf.TryGetValue(b.Id, out int f)) return new Color(0.85f, 0.85f, 0.85f);
        return FingerColors[f];
    }

    // ---------------- build / teardown ----------------

    void Build()
    {
        Teardown();
        _mpb = new MaterialPropertyBlock();

        _root = new GameObject("__HandSkeletonViz").transform;
        _root.SetParent(null, false);

        int n = skeleton.Bones.Count;
        for (int i = 0; i < n; i++)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            go.name = $"J{i}_{skeleton.Bones[i].Id}";
            go.transform.SetParent(_root, false);
            var col = go.GetComponent<Collider>();
            if (col != null) Destroy(col);
            var r = go.GetComponent<Renderer>();
            r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            r.receiveShadows = false;
            if (_mat == null) _mat = overrideMaterial != null ? overrideMaterial : new Material(r.sharedMaterial);
            r.sharedMaterial = _mat;
            r.enabled = drawJoints;
            _joints.Add(r);

            var lgo = new GameObject($"B{i}");
            lgo.transform.SetParent(_root, false);
            var lr = lgo.AddComponent<LineRenderer>();
            lr.useWorldSpace = true;
            lr.positionCount = 2;
            lr.startWidth = lr.endWidth = boneWidth;
            lr.numCapVertices = 2;
            lr.sharedMaterial = _mat;
            lr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            lr.receiveShadows = false;
            _bonesLR.Add(lr);
        }

        Debug.Log($"[HandSkeletonVisualizer] built {n} joints. SkeletonType={skeleton.GetSkeletonType()}");
        _built = true;
    }

    void Teardown()
    {
        _joints.Clear();
        _bonesLR.Clear();
        if (_root != null) Destroy(_root.gameObject);
        _root = null;
        _built = false;
    }

    void SetActive(bool on)
    {
        if (_root != null && _root.gameObject.activeSelf != on) _root.gameObject.SetActive(on);
    }

    // Built-in(_Color) / URP(_BaseColor) 둘 다 대응
    void Tint(Renderer r, Color c)
    {
        r.GetPropertyBlock(_mpb);
        _mpb.SetColor("_Color", c);
        _mpb.SetColor("_BaseColor", c);
        r.SetPropertyBlock(_mpb);
    }
}
