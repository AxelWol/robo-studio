# Signs BraccioStudio.exe with your code-signing certificate. Any PIN or code is asked for by the certificate's own software.
param([string]$Thumbprint, [string]$TimestampServer='http://time.certum.pl')
$ErrorActionPreference='Stop'
$exe=Join-Path $PSScriptRoot 'BraccioStudio.exe'
$now=Get-Date
$certs=@(Get-ChildItem Cert:\CurrentUser\My -CodeSigningCert | Where-Object {
    $_.HasPrivateKey -and $_.NotBefore -le $now -and $_.NotAfter -gt $now -and $_.Subject -ne $_.Issuer -and
    (-not $Thumbprint -or $_.Thumbprint -eq $Thumbprint) })
if(-not $certs){ throw 'No usable code-signing certificate found. Start the certificate software (for Certum: SimplySign Desktop), sign in, and try again.' }
if($certs.Count -gt 1){ $certs | Format-Table Thumbprint,Subject,NotAfter | Out-Host; throw 'Several certificates found. Run again with -Thumbprint and the one to use.' }
"Signing as: $($certs[0].Subject)"
$null=Set-AuthenticodeSignature -FilePath $exe -Certificate $certs[0] -HashAlgorithm SHA256 -IncludeChain NotRoot -TimestampServer $TimestampServer
$s=Get-AuthenticodeSignature $exe
if($s.Status -ne 'Valid'){ throw "Signature is not valid: $($s.Status) $($s.StatusMessage)" }
if(-not $s.TimeStamperCertificate){ throw 'Signed, but without a timestamp: the signature would end with the certificate.' }
'Signed and valid.'
