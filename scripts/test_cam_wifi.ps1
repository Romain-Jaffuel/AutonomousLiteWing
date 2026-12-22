# Camera over the drone's Wi-Fi, from a laptop whose only Wi-Fi is also its
# internet: switch to the drone, measure, write everything to a file, switch
# back. Needs elevation for the fixed address the drone requires.
#
#   powershell -ExecutionPolicy Bypass -File scripts\test_cam_wifi.ps1 -MotDePasse <cle du drone>

param([Parameter(Mandatory)][string]$MotDePasse)
$ErrorActionPreference = 'Continue'
$racine = Split-Path -Parent $PSScriptRoot
$uv = "$env:USERPROFILE\.local\bin\uv.exe"
$py = Join-Path $racine '.venv-vision\Scripts\python.exe'
$carte = 'WiFi'
# The drone's network is the only one named LiteWing_<MAC>.
$ssid = (netsh wlan show networks | Select-String 'SSID \d+ : (LiteWing_\w+)' |
    Select-Object -First 1).Matches.Groups[1].Value
if (-not $ssid) { Write-Host 'aucun reseau LiteWing_ visible'; exit 1 }
$sortie = Join-Path $racine ("data\cam_wifi\" + (Get-Date -Format 'yyyy-MM-dd_HHmmss'))
New-Item -ItemType Directory -Force $sortie | Out-Null
$journal = Join-Path $sortie 'resultat.txt'
# UTF-8: Tee-Object writes UTF-16 on Windows PowerShell.
function Note($t) { Write-Host $t; "$t" | Out-File -FilePath $journal -Append -Encoding utf8 }
# ping.exe, not Test-Connection: the latter throws while the adapter changes network.
function Joignable($ip) { ping.exe -n 1 -w 1000 $ip | Out-Null; $LASTEXITCODE -eq 0 }

Write-Host "NE PAS FERMER cette fenetre : elle remet le Wi-Fi normal a la fin." -ForegroundColor Yellow

# Where to come back to afterwards.
# netsh cannot read the current SSID without location services; the
# connection profile name is the SSID and needs no such permission.
$retour = (Get-NetConnectionProfile -InterfaceAlias $carte -ErrorAction SilentlyContinue).Name
Note "reseau d'origine : $retour"

if (-not (netsh wlan show profiles | Select-String $ssid)) {
    $xml = @"
<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
  <name>$ssid</name>
  <SSIDConfig><SSID><name>$ssid</name></SSID></SSIDConfig>
  <connectionType>ESS</connectionType><connectionMode>manual</connectionMode>
  <MSM><security>
    <authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>
    <sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>$MotDePasse</keyMaterial></sharedKey>
  </security></MSM>
</WLANProfile>
"@
    $f = Join-Path $env:TEMP 'litewing_profil.xml'
    $xml | Out-File -Encoding utf8 $f
    netsh wlan add profile filename="$f" | Out-Null
    Remove-Item $f
}

try {
    # The drone hands out no DHCP lease.
    netsh interface ip set address name="$carte" static 192.168.43.100 255.255.255.0 | Out-Null
    netsh wlan connect name="$ssid" | Out-Null
    $t = Get-Date
    while (-not (Joignable 192.168.43.42) -and ((Get-Date) - $t).TotalSeconds -lt 30) {}
    Note "drone joignable : $(Joignable 192.168.43.42)"
    Note "camera joignable : $(Joignable 192.168.43.50)"
    try { Note ("etat camera : " + (Invoke-WebRequest http://192.168.43.50/etat -UseBasicParsing -TimeoutSec 5).Content) }
    catch { Note "etat camera : injoignable ($_)" }

    Set-Location $racine
    Note "`n=== lw.py cam : ping du drone sans puis avec flux ==="
    & $uv run scripts/lw.py cam --duree 30 --pings 30 --sortie "$sortie" 2>&1 | ForEach-Object { Note $_ }
    Note "`n=== vision.py sur le flux Wi-Fi, 30 s ==="
    & $py scripts/vision.py --source http://192.168.43.50:81/stream --rerun non --duree 30 `
        --apercu "$sortie\apercu.jpg" 2>&1 | Select-String 'images|rapport|optique|Error' | ForEach-Object { Note $_ }
    try { Note ("etat camera apres : " + (Invoke-WebRequest http://192.168.43.50/etat -UseBasicParsing -TimeoutSec 5).Content) }
    catch { Note "etat camera apres : injoignable" }
}
finally {
    netsh interface ip set address name="$carte" dhcp | Out-Null
    # Unknown origin: dropping the drone lets Windows rejoin its usual network.
    if ($retour) { netsh wlan connect name="$retour" | Out-Null } else { netsh wlan disconnect | Out-Null }
    Note "`nretour sur $retour"
    Note "resultats : $journal"
}
Start-Sleep 5
