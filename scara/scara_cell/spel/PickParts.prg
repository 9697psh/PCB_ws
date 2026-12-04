' =====================================================================================
' PickParts.prg  -  Vision conveyor tracking pick & orient-place for Pico W boards
' DRAFT for Epson RC+ (SPEL+). Structure follows the official RC+ 8.0 Conveyor Tracking
' "Sample Program" (vision conveyor, straight). Lines marked TODO(VERIFY) use features
' that were NOT confirmed in the manual yet - check them on the real controller first.
' Simulation counterpart: ~/scara_cell/ros/epson_cnv_node.py (same flow, emulated queue)
' =====================================================================================

#define CNV        1        ' conveyor number (set in RC+ conveyor wizard)
#define TRIG_IO    10       ' output: camera trigger + encoder latch (sample uses pin 10)  TODO(VERIFY) wiring
#define VAC_IO     12       ' output: vacuum valve (cups A+B)                              TODO(VERIFY) wiring
#define VACSW_A    8        ' input: vacuum switch cup A (RP2040)                          TODO(VERIFY) wiring
#define VACSW_B    9        ' input: vacuum switch cup B (RF shield)                       TODO(VERIFY) wiring
#define NSLOT      6        ' tray pockets per container

Global Real gPartU(200)     ' board angle (deg) for each queue entry, same order as the queue
Global Integer gQueCount    ' how many entries we mirrored in gPartU
Global Integer gSlot        ' next free tray pocket (0..5)
Global Boolean gContainerReady

Function main
  Motor On
  Power High
  Speed 30
  Accel 30, 30
  gQueCount = 0
  gSlot = 0
  gContainerReady = True
  Xqt ScanConveyorStrobed   ' task 1: vision -> queue
  Xqt PickParts             ' task 2: tracking pick -> oriented place
Fend

' -------------------------------------------------------------------------------------
' Task 1: camera trigger + encoder latch (one output does both), then queue every part
' -------------------------------------------------------------------------------------
Function ScanConveyorStrobed
  Integer i, numFound, state, nBefore
  Boolean found
  Real x, y, u
  Off TRIG_IO
  Do
    VRun FindParts                      ' FindParts: vision sequence (board blob + USB direction)
    On TRIG_IO                          ' camera trigger + encoder latch
    Do
      VGet FindParts.AcquireState, state
    Loop Until state = 3
    VGet FindParts.Parts.NumberFound, numFound
    For i = 1 To numFound
      VGet FindParts.Parts.CameraXYU(i), found, x, y, u
      ' The controller rejects a point that is too close to an existing queue entry
      ' (same part seen again). Mirror the angle only when the queue really grew.
      nBefore = Cnv_QueLen(CNV)                                   ' TODO(VERIFY) Cnv_QueLen without area argument = all entries
      Cnv_QueAdd CNV, Cnv_Point(CNV, x, y)
      If Cnv_QueLen(CNV) > nBefore Then
        gPartU(gQueCount) = u                                     ' board +y (USB side) angle from vision, deg
        gQueCount = gQueCount + 1
      EndIf
    Next i
    Off TRIG_IO
    Wait 0.1
  Loop
Fend

' -------------------------------------------------------------------------------------
' Task 2: wait for a part in the pickup area, track it, pick with both cups, orient, place
' -------------------------------------------------------------------------------------
Function PickParts
  Real uPick, uPlace
  OnErr GoTo ErrHandler
  Cnv_Mode CNV, 1                       ' tracking mode (sample: Cnv_Mode 1,1)
WaitParts:
  Do
    Wait Cnv_QueLen(CNV, CNV_QUELEN_PICKUPAREA) > 0
    ' gripper x axis = board +y, so tool U = board angle + 90
    uPick = gPartU(0) + 90
    Jump Cnv_QueGet(CNV) :U(uPick)      ' TODO(VERIFY) ":U()" on a queue point for SCARA (shown for 6-axis in the guide)
    On VAC_IO
    Wait 0.15                           ' robot keeps tracking the conveyor during this wait
    If Sw(VACSW_A) = Off Or Sw(VACSW_B) = Off Then
      ' one cup only = missing part suspected, none = pick failed -> let it go downstream
      Off VAC_IO
      Cnv_QueRemove CNV, 0
      Call PopAngle
      GoTo WaitParts
    EndIf
    Wait gContainerReady = True         ' hold the board while the container is exchanged
    ' place so that the board +y (USB) points to tray +Y: tool U = tray angle + 90
    uPlace = 0 + 90
    Jump PlacePoint(gSlot) :U(uPlace)   ' PlacePoint(): taught pocket points P10..P15 (Z = 0.3 mm above pocket floor)
    Off VAC_IO
    Wait 0.05
    Cnv_QueRemove CNV, 0
    Call PopAngle
    gSlot = gSlot + 1
    If gSlot >= NSLOT Then
      Call ExchangeContainer
      gSlot = 0
    EndIf
  Loop
  Exit Function
ErrHandler:
  If ErrNum = 4406 Then                 ' queue data outside the set area (passed downstream)
    Cnv_QueRemove CNV, 0
    Call PopAngle
    EResume WaitParts
  Else
    Print "Error: ", ErrNum, " ", ErrMsg$(ErrNum)
    Error 8000
  EndIf
Fend

Function PlacePoint(slot As Integer) As String
  ' TODO(VERIFY) return-type handling; simplest is a Select on slot -> P10..P15
Fend

Function PopAngle
  Integer k
  For k = 1 To gQueCount - 1
    gPartU(k - 1) = gPartU(k)
  Next k
  If gQueCount > 0 Then gQueCount = gQueCount - 1
Fend

Function ExchangeContainer
  gContainerReady = False
  ' TODO: signal the container conveyor / AMR and wait for an empty container
  gContainerReady = True
Fend
