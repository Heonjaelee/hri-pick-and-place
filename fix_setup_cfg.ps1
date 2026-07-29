# fix_setup_cfg.ps1
#
# ROS2 ament_python 패키지에 누락된 setup.cfg를 생성한다. (Windows PowerShell용)
#
# [문제]
#   colcon build 후 install/<pkg>/lib/<pkg>/ 디렉토리가 생기지 않아
#   ros2 launch 시 "libexec directory does not exist" 에러 발생.
#
# [원인]
#   setup.cfg가 없으면 setuptools가 실행 파일(console_scripts)을
#   install/<pkg>/bin/ 에 설치한다. 하지만 ROS2는 실행 파일을
#   install/<pkg>/lib/<pkg>/ 에서 찾으므로 노드를 실행할 수 없다.
#
# [사용법]
#   저장소 최상위 폴더에서 PowerShell로 실행
#     cd D:\Desktop\DGIST\UGRP\hri_robot_ws
#     powershell -ExecutionPolicy Bypass -File fix_setup_cfg.ps1
#
#   실행 후 git commit & push. 빌드는 하지 않아도 된다.
#   (실제 빌드는 리눅스 환경의 팀원이 git pull 후 진행)

$pkgs = 'hri_camera', 'hri_quest', 'hri_perception', 'hri_control', 'hri_bringup'

if (-not (Test-Path 'src')) {
    Write-Host "오류: src 폴더가 없습니다. 저장소 최상위에서 실행하세요." -ForegroundColor Red
    Write-Host "  예: cd D:\Desktop\DGIST\UGRP\hri_robot_ws"
    exit 1
}

foreach ($p in $pkgs) {
    $dir = Join-Path 'src' $p
    if (-not (Test-Path $dir)) {
        Write-Host "건너뜀: $dir 없음" -ForegroundColor Yellow
        continue
    }

    # 여기서 `$base 는 리터럴 $base 로 기록됨 (setuptools가 런타임에 해석)
    $content = @"
[develop]
script_dir=`$base/lib/$p
[install]
install_scripts=`$base/lib/$p
"@

    $path = Join-Path $dir 'setup.cfg'
    # LF 줄바꿈으로 저장 (리눅스에서 빌드하므로)
    $lf = $content -replace "`r`n", "`n"
    [System.IO.File]::WriteAllText(
        (Join-Path $PWD $path), $lf, (New-Object System.Text.UTF8Encoding $false))

    Write-Host "생성: $path" -ForegroundColor Green
}

Write-Host ""
Write-Host "완료. 이제 GitHub에 올리세요:" -ForegroundColor Cyan
Write-Host "  git add ."
Write-Host "  git commit -m `"[전체] ament_python 패키지에 누락된 setup.cfg 추가`""
Write-Host "  git push"
Write-Host ""
Write-Host "한국 팀은 git pull 후 클린 재빌드:"
Write-Host "  rm -rf build install log"
Write-Host "  colcon build --symlink-install"
