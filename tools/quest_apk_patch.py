#!/usr/bin/env python3
"""
설치된 Hri_Quest 앱을 재빌드 없이 수정한다 (씬 데이터의 값만 바꾼 뒤 재서명·설치).

  .venv/bin/python tools/quest_apk_patch.py                     # 기본: 연결 켜기 + 커서 절반
  .venv/bin/python tools/quest_apk_patch.py --cursor 24 --dwell 68
  .venv/bin/python tools/quest_apk_patch.py --no-install        # APK 만 만들기

원본: unity/apk_backup/Hri_Quest_original_20260908.apk (다른 PC 빌드, 2026-09-08)
서명 키: unity/apk_backup/ugrp-debug.keystore — 원본과 키가 달라 처음 한 번은 앱을 지우고 설치했다.
         이후로는 같은 키라 덮어쓰기(-r)가 되고 권한도 유지된다.

바꾸는 값 (level0 씬):
  QuestSender.connectOnStart  0 → 1   (입력 8766 연결)
  CursorUI / HandCursorUI / AlignmentIndicator / DwellProgressUI  RectTransform.m_SizeDelta
    (AlignmentIndicator = 시선·손 커서가 겹쳤을 때 나오는 표시, 원본 64)
되돌리기: adb uninstall com.DefaultCompany.Hri_Quest && adb install <원본 APK>
"""
from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys
import tempfile
import zipfile

import UnityPy

ROOT = pathlib.Path(__file__).resolve().parent.parent
BACKUP = ROOT / "unity/apk_backup"
ORIGINAL = BACKUP / "Hri_Quest_original_20260908.apk"
KEYSTORE = BACKUP / "ugrp-debug.keystore"
BT = pathlib.Path("/home/ugrp32/Unity/Hub/Editor/2022.3.62f3/Editor/Data/PlaybackEngines/"
                  "AndroidPlayer/SDK/build-tools/34.0.0")
PKG = "com.DefaultCompany.Hri_Quest"
BUNDLE = "assets/bin/Data/data.unity3d"
SENDER_ADDR = b"ws://127.0.0.1:8766"


def patch_bundle(data: bytes, connect: bool, sizes: dict[str, float]) -> bytes:
    with tempfile.NamedTemporaryFile(suffix=".unity3d") as tmp:
        tmp.write(data); tmp.flush()
        env = UnityPy.load(tmp.name)
        objs = [o for o in env.objects if o.assets_file.name == "level0"]
        names = {}
        for o in objs:
            if o.type.name == "GameObject":
                names[o.path_id] = o.read().m_Name
        done = set()
        for o in objs:
            if connect and o.type.name == "MonoBehaviour":
                raw = bytearray(o.get_raw_data())
                i = raw.find(SENDER_ADDR)
                if i >= 0:
                    j = (i + len(SENDER_ADDR) + 3) & ~3
                    print(f"  QuestSender.connectOnStart {raw[j]} → 1")
                    raw[j] = 1
                    o.set_raw_data(bytes(raw)); done.add("connect")
            if o.type.name == "RectTransform":
                tree = o.read_typetree()
                go = names.get(tree["m_GameObject"]["m_PathID"])
                if go in sizes:
                    sd = tree["m_SizeDelta"]
                    print(f"  {go}: {sd['x']}x{sd['y']} → {sizes[go]}x{sizes[go]}")
                    sd["x"] = sd["y"] = float(sizes[go])
                    o.save_typetree(tree); done.add(go)
        missing = (({"connect"} if connect else set()) | set(sizes)) - done
        if missing:
            sys.exit(f"씬에서 찾지 못함: {missing}")
        return next(iter(env.files.values())).save(packer="original")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cursor", type=float, default=16, help="시선·손 커서 크기 (원본 32)")
    ap.add_argument("--dwell", type=float, default=45, help="응시 진행 링 크기 (원본 90)")
    ap.add_argument("--align", type=float, default=32, help="커서 겹침 표시 크기 (원본 64)")
    ap.add_argument("--no-connect", action="store_true", help="connectOnStart 를 바꾸지 않는다")
    ap.add_argument("--out", default=str(BACKUP / "Hri_Quest_patched.apk"))
    ap.add_argument("--no-install", action="store_true")
    a = ap.parse_args()

    src = zipfile.ZipFile(ORIGINAL)
    print(f"원본: {ORIGINAL.name}")
    bundle = patch_bundle(src.read(BUNDLE), not a.no_connect,
                          {"CursorUI": a.cursor, "HandCursorUI": a.cursor,
                           "AlignmentIndicator": a.align, "DwellProgressUI": a.dwell})
    with tempfile.TemporaryDirectory() as d:
        d = pathlib.Path(d)
        with zipfile.ZipFile(d / "u.apk", "w") as out:
            for info in src.infolist():
                zi = zipfile.ZipInfo(info.filename, date_time=info.date_time)
                zi.compress_type, zi.external_attr = info.compress_type, info.external_attr
                out.writestr(zi, bundle if info.filename == BUNDLE else src.read(info.filename))
        subprocess.run([BT / "zipalign", "-f", "-p", "4", d / "u.apk", d / "a.apk"], check=True)
        subprocess.run([BT / "apksigner", "sign", "--ks", KEYSTORE, "--ks-pass", "pass:android",
                        "--key-pass", "pass:android", "--ks-key-alias", "ugrp",
                        "--out", a.out, d / "a.apk"], check=True)
    subprocess.run([BT / "apksigner", "verify", a.out], check=True)
    print(f"APK: {a.out}")
    if a.no_install:
        return 0
    subprocess.run(["adb", "install", "-r", a.out], check=True)
    for perm in ("com.oculus.permission.EYE_TRACKING", "horizonos.permission.EYE_TRACKING"):
        subprocess.run(["adb", "shell", "pm", "grant", PKG, perm], check=False)
    print("설치 완료 (시선 추적 권한 부여)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
