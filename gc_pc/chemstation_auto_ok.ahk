; When the "Load Sequence: 8890" dialog appears, press Enter (OK).
SetTitleMatchMode 2

Loop {
if WinExist("Load Sequence: 8890") {
WinActivate
Sleep 100
Send "{Enter}"  ; OK button
Sleep 500
}
Sleep 200
}