# =============================================================
#  AGV kodunu Windows PC'den Raspberry Pi'ye gönderir (SSH).
#  agv-pi klasörünün içinde PowerShell aç ve çalıştır:
#
#    .\pi-gonder.ps1                     kodu gönder + servisi yeniden başlat
#    .\pi-gonder.ps1 -Kur                ilk sefer: install.sh de çalışsın
#    .\pi-gonder.ps1 -Arduino            Mega kodunu her durumda yeniden yükle
#    .\pi-gonder.ps1 -Test               Pi'de testleri de çalıştır
#    .\pi-gonder.ps1 -AnahtarKur         bir kez: şifresiz SSH anahtarı kur
#    .\pi-gonder.ps1 -Pi agv@192.168.1.50   agv.local çözülmezse IP ver
#
#  "çalıştırma devre dışı" hatası alırsan bir kez:
#    Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
#  Mega kodu (agv_mega.ino) değiştiyse Pi bunu fark edip Mega'yı kendisi yükler.
# =============================================================
param(
  [string]$Pi = "agv@agv.local",
  [switch]$Kur,
  [switch]$Arduino,
  [switch]$Test,
  [switch]$AnahtarKur
)
$ErrorActionPreference = "Stop"
$Src = $PSScriptRoot

foreach ($cmd in "ssh", "scp", "tar") {
  if (-not (Get-Command $cmd -ErrorAction SilentlyContinue)) {
    Write-Host "!! '$cmd' bulunamadı. Ayarlar > Uygulamalar > İsteğe bağlı özellikler > 'OpenSSH İstemcisi' ekle." -ForegroundColor Red
    exit 1
  }
}

if ($AnahtarKur) {
  $key = "$env:USERPROFILE\.ssh\id_ed25519"
  if (-not (Test-Path "$key.pub")) {
    New-Item -ItemType Directory -Force "$env:USERPROFILE\.ssh" | Out-Null
    ssh-keygen -t ed25519 -N '""' -f $key
  }
  Get-Content "$key.pub" | ssh $Pi "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
  Write-Host "✔ Anahtar kuruldu. Artık şifre sorulmayacak." -ForegroundColor Green
  exit 0
}

$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$tgz = Join-Path $env:TEMP "agv-pi_$stamp.tgz"
Write-Host "==> Paketleniyor: $Src"
tar -czf $tgz --exclude=__pycache__ --exclude=.git --exclude=*.pyc --exclude=.vscode -C $Src .
if ($LASTEXITCODE -ne 0) { Write-Host "!! tar hata verdi" -ForegroundColor Red; exit 1 }

$flags = @()
if ($Kur) { $flags += "--kur" }
if ($Arduino) { $flags += "--arduino" }
if ($Test) { $flags += "--test" }
$remote = "/tmp/agv-pi_$stamp"

Write-Host "==> Pi'ye gönderiliyor: $Pi"
scp -q $tgz "${Pi}:/tmp/agv-pi.tgz"
if ($LASTEXITCODE -ne 0) {
  Write-Host "!! Pi'ye ulaşılamadı. Pi açık mı, aynı ağda mısın? agv.local çalışmıyorsa: .\pi-gonder.ps1 -Pi agv@<IP>" -ForegroundColor Red
  exit 1
}
Remove-Item $tgz
ssh -t $Pi "rm -rf $remote && mkdir -p $remote && tar -xzf /tmp/agv-pi.tgz -C $remote && rm /tmp/agv-pi.tgz && bash $remote/tools/uzak-guncelle.sh $remote $($flags -join ' ')"
Write-Host ""
Write-Host "Arayüz: http://agv.local:8080" -ForegroundColor Cyan
