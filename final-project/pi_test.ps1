# pi_test.ps1 - tracker.cpp를 Pi로 보내고 빌드 (C:\esd 에서 실행)
#   사용: .\pi_test.ps1            -> 보내기 + 빌드만
#         .\pi_test.ps1 -Run       -> 빌드 후 ./balltrack --target pingpong --predict --log run.csv 실행 (Ctrl+C로 종료)
#         .\pi_test.ps1 -Get       -> Pi의 run.csv 를 C:\esd 로 가져오기
param([switch]$Run, [switch]$Get)
Set-Location $PSScriptRoot
if ($Get) { scp pi4:~/run.csv .\run.csv; exit }
scp .\tracker.cpp pi4:~/
ssh -t pi4 "sudo systemctl stop tracker 2>/dev/null; g++ -O2 -std=c++17 -I/usr/include/opencv4 -o balltrack tracker.cpp -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -lpthread && echo BUILD_OK$(if ($Run) { ' && ./balltrack --target pingpong --predict --log run.csv' })"
