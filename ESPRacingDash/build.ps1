# TusDash 원클릭 빌드 & 플래시 자동화 스크립트
# 사용 방법: PowerShell에서 .\build.ps1 실행

$ErrorActionPreference = "Stop"

# 1. ESP-IDF v5.3.5 파워셸 기본 환경 탐색
$idf_path = "C:\Espressif\tools\Microsoft.v5.3.5.PowerShell_profile.ps1"

if (-not (Test-Path $idf_path)) {
    Write-Host "⚠️ ESP-IDF v5.3.5 환경 초기화 스크립트를 찾지 못했습니다." -ForegroundColor Yellow
    $idf_path = Read-Host "👉 C:\Espressif\tools\... 아래의 PowerShell_profile.ps1 파일 경로를 입력해 주세요"
}

if (Test-Path $idf_path) {
    Write-Host "🚀 ESP-IDF 환경 적재 중..." -ForegroundColor Green
    . $idf_path
} else {
    Write-Host "❌ 프로필 스크립트를 적재할 수 없어 빌드를 취소합니다." -ForegroundColor Red
    Exit
}

# 2. 대화형 작업 선택 안내
Write-Host "`n==================================================" -ForegroundColor Cyan
Write-Host "        TusDash 대시보드 자동 빌드 헬퍼" -ForegroundColor Cyan
Write-Host "==================================================" -ForegroundColor Cyan
Write-Host " 1 : 소스코드 컴파일 및 빌드만 수행 (Build)"
Write-Host " 2 : 빌드 후 보드에 펌웨어 업로드 (Build & Flash)"
Write-Host " 3 : 보드 시리얼 디버그 로그 출력 (Monitor Only)"
Write-Host "--------------------------------------------------" -ForegroundColor Gray

$choice = Read-Host "👉 수행할 번호를 선택하세요"

switch ($choice) {
    "1" {
        Write-Host "`n🔨 펌웨어 빌드를 개시합니다..." -ForegroundColor Cyan
        idf.py build
        Write-Host "`n✔ 빌드가 완료되었습니다! build/ 폴더에서 바이너리를 확인하세요." -ForegroundColor Green
    }
    "2" {
        $port = Read-Host "`n🔌 COM 포트를 지정하세요 (예: COM3) [공란으로 엔터 치면 자동으로 포트 검색]"
        Write-Host "`n🔨 컴파일 후 보드 장치로 플래싱 주입을 개시합니다..." -ForegroundColor Cyan
        if ($port -eq "") {
            idf.py build flash
        } else {
            idf.py -p $port build flash
        }
        Write-Host "`n✔ 펌웨어 플래싱이 완료되었습니다!" -ForegroundColor Green
    }
    "3" {
        $port = Read-Host "`n🔌 COM 포트를 지정하세요 (예: COM3) [공란으로 엔터 치면 자동으로 포트 검색]"
        Write-Host "`n🖥 시리얼 로그 모니터링을 연결합니다... (종료는 Ctrl + ])" -ForegroundColor Cyan
        if ($port -eq "") {
            idf.py monitor
        } else {
            idf.py -p $port monitor
        }
    }
    default {
        Write-Host "❌ 선택 범위가 아닙니다. 종료합니다." -ForegroundColor Red
    }
}
