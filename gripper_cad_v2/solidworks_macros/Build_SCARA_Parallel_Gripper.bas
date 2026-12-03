' ============================================================================
' SolidWorks VBA Macro: SCARA Parallel Rack-and-Pinion Gripper (V2)
' Generates 5 parametric, 3D-printable .SLDPRT parts in C:\SCARA_Gripper_V2\
'
' Architecture:
'   - Coaxial vertical wrist mount (zero forward overhang on Wrist Servo)
'   - Enclosed Module 1.0 Rack-and-Pinion (14T pinion, 14 mm pitch diameter)
'   - Dual linear guide rails + parallel V-groove gripping fingers (0-52 mm)
'   - Actuator: 1x MG90S metal-gear micro-servo (22.8 x 12.2 x 28.5 mm)
'
' Usage in SolidWorks:
'   Tools -> Macro -> New... -> paste this code -> Save -> Run (F5)
' ============================================================================
Option Explicit

' --- SolidWorks API Constants (no external type-lib needed) ---
Const swDefaultTemplatePart As Long = 11
Const swEndCondBlind As Long = 0
Const swEndCondThroughAll As Long = 1
Const swSaveAsCurrentVersion As Long = 0
Const swSaveAsOptions_Silent As Long = 1

' --- Output Directory ---
Const OUT_DIR As String = "C:\SCARA_Gripper_V2\"

' --- Parametric Dimensions (in meters) ---
Const HSG_L As Double = 0.064       ' Housing length (X): 64.0 mm
Const HSG_W As Double = 0.034       ' Housing width  (Y): 34.0 mm
Const HSG_TOP_H As Double = 0.020   ' Top housing height (Z): 20.0 mm
Const HSG_BOT_H As Double = 0.006   ' Bottom plate height (Z): 6.0 mm

Const WRIST_BOSS_D As Double = 0.016 ' Coaxial wrist horn boss diameter
Const WRIST_BOSS_H As Double = 0.004 ' Coaxial wrist horn boss height
Const WRIST_HOLE_D As Double = 0.0026 ' M2.5 center screw hole

Const SERVO_L As Double = 0.0232    ' MG90S pocket length (+0.4 mm clearance)
Const SERVO_W As Double = 0.0126    ' MG90S pocket width  (+0.4 mm clearance)
Const SERVO_POCKET_D As Double = 0.014 ' Servo recess depth from top

Const RAIL_W As Double = 0.0062     ' Linear rail channel width (6.2 mm)
Const RAIL_H As Double = 0.0090     ' Rack chamber height (9.0 mm)
Const RAIL_Y_OFF As Double = 0.0102 ' Rail center offset in Y

Const BOLT_X As Double = 0.027      ' M3 corner bolt X offset
Const BOLT_Y As Double = 0.012      ' M3 corner bolt Y offset
Const BOLT_D As Double = 0.0032     ' M3 clearance hole diameter

Const PINION_MOD As Double = 0.001  ' Module 1.0
Const PINION_Z As Long = 14         ' 14 teeth
Const PINION_H As Double = 0.008    ' 8.0 mm face width
Const PINION_BORE_D As Double = 0.005 ' 5.0 mm MG90S spline bore

Const JAW_RACK_L As Double = 0.048  ' Rack slider length (48.0 mm)
Const JAW_RAIL_W As Double = 0.0058 ' Slider rail width (5.8 mm)
Const JAW_RAIL_H As Double = 0.0076 ' Slider height (7.6 mm)
Const JAW_FINGER_L As Double = 0.048 ' Downward parallel finger length (48.0 mm)
Const JAW_FINGER_W As Double = 0.010 ' Finger thickness (10.0 mm)
Const JAW_FINGER_T As Double = 0.012 ' Finger depth (12.0 mm)

Sub main()
    Dim swApp As Object
    Set swApp = Application.SldWorks

    EnsureDir OUT_DIR

    CreateHousingTop swApp, OUT_DIR
    CreateHousingBottom swApp, OUT_DIR
    CreatePinionGear swApp, OUT_DIR
    CreateSlidingJaw swApp, OUT_DIR, "04_Jaw_Left.SLDPRT", True
    CreateSlidingJaw swApp, OUT_DIR, "05_Jaw_Right.SLDPRT", False

    MsgBox "Done! All 5 SolidWorks parts created in:" & vbCrLf & OUT_DIR, vbInformation, "SCARA Gripper V2"
End Sub

' ============================================================================
' Helper: Ensure output directory exists
' ============================================================================
Sub EnsureDir(ByVal dirPath As String)
    On Error Resume Next
    If Dir(dirPath, vbDirectory) = "" Then
        MkDir dirPath
    End If
    On Error GoTo 0
End Sub

' ============================================================================
' Helper: Open new part document & save/close
' ============================================================================
Function NewPartDoc(swApp As Object) As Object
    Dim tpl As String
    tpl = swApp.GetUserPreferenceStringValue(swDefaultTemplatePart)
    Set NewPartDoc = swApp.NewDocument(tpl, 0, 0, 0)
End Function

Sub SaveAndClosePart(swApp As Object, swModel As Object, ByVal fullPath As String)
    Dim errs As Long, warns As Long
    swModel.ViewZoomtofit2
    swModel.Extension.SaveAs3 fullPath, swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, Nothing, errs, warns
    swApp.CloseDoc swModel.GetTitle
End Sub

Function SelectTopPlane(swModel As Object) As Boolean
    Dim planes As Variant
    Dim i As Long
    planes = Array("Top Plane", "Top", "Ebene oben", "Plan de dessus")
    For i = LBound(planes) To UBound(planes)
        If swModel.Extension.SelectByID2(CStr(planes(i)), "PLANE", 0, 0, 0, False, 0, Nothing, 0) Then
            SelectTopPlane = True
            Exit Function
        End If
    Next i
    SelectTopPlane = False
End Function

Function SelectFrontPlane(swModel As Object) As Boolean
    Dim planes As Variant
    Dim i As Long
    planes = Array("Front Plane", "Front", "Ebene vorne", "Plan de face")
    For i = LBound(planes) To UBound(planes)
        If swModel.Extension.SelectByID2(CStr(planes(i)), "PLANE", 0, 0, 0, False, 0, Nothing, 0) Then
            SelectFrontPlane = True
            Exit Function
        End If
    Next i
    SelectFrontPlane = False
End Function

Sub DoExtrudeBoss(swModel As Object, ByVal depth As Double, Optional ByVal reverseDir As Boolean = False)
    swModel.FeatureManager.FeatureExtrusion2 True, False, reverseDir, _
        swEndCondBlind, swEndCondBlind, depth, 0, _
        False, False, False, False, 0, 0, _
        False, False, False, False, True, True, True, 0, 0, False
End Sub

Sub DoExtrudeCut(swModel As Object, ByVal depth As Double, Optional ByVal throughAll As Boolean = False, Optional ByVal reverseDir As Boolean = False)
    Dim endCond As Long
    If throughAll Then
        endCond = swEndCondThroughAll
    Else
        endCond = swEndCondBlind
    End If
    swModel.FeatureManager.FeatureCut2 True, False, reverseDir, _
        endCond, swEndCondBlind, depth, 0, _
        False, False, False, False, 0, 0, _
        False, False, False, False, False, True, True
End Sub

' ============================================================================
' PART 1: 01_Housing_Top.SLDPRT
' ============================================================================
Sub CreateHousingTop(swApp As Object, ByVal outDir As String)
    Dim swModel As Object
    Dim skMgr As Object
    Set swModel = NewPartDoc(swApp)
    Set skMgr = swModel.SketchManager

    ' 1. Main housing block (64 x 34 x 20 mm)
    SelectTopPlane swModel
    skMgr.InsertSketch True
    skMgr.CreateCenterRectangle 0, 0, 0, HSG_L / 2#, HSG_W / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, HSG_TOP_H, False

    ' 2. Coaxial wrist servo-horn boss on top face (Z = HSG_TOP_H)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, HSG_TOP_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius 0, 0, 0, WRIST_BOSS_D / 2#
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, WRIST_BOSS_H, False

    ' 3. Center M2.5 wrist screw hole & pinion shaft bore (through all)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, HSG_TOP_H + WRIST_BOSS_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius 0, 0, 0, WRIST_HOLE_D / 2#
    skMgr.InsertSketch True
    DoExtrudeCut swModel, 0, True, False

    ' 4. Bottom rack-and-pinion chamber + MG90S servo pocket (cut upward from Z = 0)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, 0, False, 0, Nothing, 0
    skMgr.InsertSketch True
    ' Pinion chamber circle (dia 18 mm)
    skMgr.CreateCircleByRadius 0, 0, 0, 0.009
    skMgr.InsertSketch True
    DoExtrudeCut swModel, RAIL_H, False, False

    ' 5. Dual linear rail channels (cut through X from Z = 0)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, 0, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCornerRectangle -HSG_L / 2#, RAIL_Y_OFF - RAIL_W / 2#, 0, HSG_L / 2#, RAIL_Y_OFF + RAIL_W / 2#, 0
    skMgr.CreateCornerRectangle -HSG_L / 2#, -RAIL_Y_OFF - RAIL_W / 2#, 0, HSG_L / 2#, -RAIL_Y_OFF + RAIL_W / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeCut swModel, RAIL_H, False, False

    ' 6. Internal MG90S servo pocket (cut upward 14 mm from Z = 2 mm)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, 0, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCenterRectangle 0, 0, 0, SERVO_L / 2#, SERVO_W / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeCut swModel, SERVO_POCKET_D, False, False

    ' 7. 4x M3 corner mounting holes
    swModel.Extension.SelectByID2 "", "FACE", BOLT_X, BOLT_Y, HSG_TOP_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius BOLT_X, BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius -BOLT_X, BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius BOLT_X, -BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius -BOLT_X, -BOLT_Y, 0, BOLT_D / 2#
    skMgr.InsertSketch True
    DoExtrudeCut swModel, 0, True, False

    SaveAndClosePart swApp, swModel, outDir & "01_Housing_Top.SLDPRT"
End Sub

' ============================================================================
' PART 2: 02_Housing_Bottom.SLDPRT
' ============================================================================
Sub CreateHousingBottom(swApp As Object, ByVal outDir As String)
    Dim swModel As Object
    Dim skMgr As Object
    Set swModel = NewPartDoc(swApp)
    Set skMgr = swModel.SketchManager

    ' 1. Bottom retaining plate (64 x 34 x 6 mm)
    SelectTopPlane swModel
    skMgr.InsertSketch True
    skMgr.CreateCenterRectangle 0, 0, 0, HSG_L / 2#, HSG_W / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, HSG_BOT_H, False

    ' 2. Central pinion support pin boss (dia 4.8 mm, 2 mm tall)
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, HSG_BOT_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius 0, 0, 0, 0.0024
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, 0.002, False

    ' 3. 4x M3 corner mounting holes (through all)
    swModel.Extension.SelectByID2 "", "FACE", BOLT_X, BOLT_Y, HSG_BOT_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius BOLT_X, BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius -BOLT_X, BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius BOLT_X, -BOLT_Y, 0, BOLT_D / 2#
    skMgr.CreateCircleByRadius -BOLT_X, -BOLT_Y, 0, BOLT_D / 2#
    skMgr.InsertSketch True
    DoExtrudeCut swModel, 0, True, False

    SaveAndClosePart swApp, swModel, outDir & "02_Housing_Bottom.SLDPRT"
End Sub

' ============================================================================
' PART 3: 03_Pinion_Gear.SLDPRT (14T Module 1.0 Spur Pinion)
' ============================================================================
Sub CreatePinionGear(swApp As Object, ByVal outDir As String)
    Dim swModel As Object
    Dim skMgr As Object
    Set swModel = NewPartDoc(swApp)
    Set skMgr = swModel.SketchManager

    Dim rp As Double, ra As Double, rf As Double
    rp = (PINION_MOD * PINION_Z) / 2#        ' 7.0 mm pitch radius
    ra = rp + PINION_MOD                     ' 8.0 mm addendum radius
    rf = rp - 1.25 * PINION_MOD              ' 5.75 mm root radius

    Dim pi As Double
    pi = 4# * Atn(1#)
    Dim dTheta As Double
    dTheta = 2# * pi / CDbl(PINION_Z)

    ' 1. Draw 14-tooth gear profile polygon
    SelectTopPlane swModel
    skMgr.InsertSketch True

    Dim i As Long
    Dim a0 As Double, a1 As Double, a2 As Double, a3 As Double, a4 As Double
    Dim x0 As Double, y0 As Double, x1 As Double, y1 As Double
    Dim x2 As Double, y2 As Double, x3 As Double, y3 As Double, x4 As Double, y4 As Double

    For i = 0 To PINION_Z - 1
        a0 = i * dTheta
        a1 = a0 + 0.18 * dTheta
        a2 = a0 + 0.30 * dTheta
        a3 = a0 + 0.52 * dTheta
        a4 = a0 + 0.64 * dTheta

        x0 = rf * Cos(a0): y0 = rf * Sin(a0)
        x1 = rf * Cos(a1): y1 = rf * Sin(a1)
        x2 = ra * Cos(a2): y2 = ra * Sin(a2)
        x3 = ra * Cos(a3): y3 = ra * Sin(a3)
        x4 = rf * Cos(a4): y4 = rf * Sin(a4)

        skMgr.CreateLine x0, y0, 0, x1, y1, 0
        skMgr.CreateLine x1, y1, 0, x2, y2, 0
        skMgr.CreateLine x2, y2, 0, x3, y3, 0
        skMgr.CreateLine x3, y3, 0, x4, y4, 0
        skMgr.CreateLine x4, y4, 0, rf * Cos((i + 1) * dTheta), rf * Sin((i + 1) * dTheta), 0
    Next i

    skMgr.InsertSketch True
    DoExtrudeBoss swModel, PINION_H, False

    ' 2. Cut central 5.0 mm servo-spline bore
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, PINION_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCircleByRadius 0, 0, 0, PINION_BORE_D / 2#
    skMgr.InsertSketch True
    DoExtrudeCut swModel, 0, True, False

    SaveAndClosePart swApp, swModel, outDir & "03_Pinion_Gear.SLDPRT"
End Sub

' ============================================================================
' PART 4 & 5: 04_Jaw_Left.SLDPRT & 05_Jaw_Right.SLDPRT
' ============================================================================
Sub CreateSlidingJaw(swApp As Object, ByVal outDir As String, ByVal fileName As String, ByVal isLeft As Boolean)
    Dim swModel As Object
    Dim skMgr As Object
    Set swModel = NewPartDoc(swApp)
    Set skMgr = swModel.SketchManager

    Dim s As Double
    If isLeft Then s = 1# Else s = -1#

    Dim pi As Double
    pi = 4# * Atn(1#)
    Dim pitch As Double
    pitch = pi * PINION_MOD                  ' ~3.1416 mm
    Dim toothH As Double
    toothH = 2.25 * PINION_MOD               ' 2.25 mm

    ' 1. Linear slider rail (48 x 5.8 x 7.6 mm)
    SelectTopPlane swModel
    skMgr.InsertSketch True
    skMgr.CreateCornerRectangle -JAW_RACK_L / 2#, -JAW_RAIL_W / 2#, 0, JAW_RACK_L / 2#, JAW_RAIL_W / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, JAW_RAIL_H, False

    ' 2. Module 1.0 Rack teeth along the inner (-s*Y) face of the slider
    swModel.Extension.SelectByID2 "", "FACE", 0, 0, JAW_RAIL_H, False, 0, Nothing, 0
    skMgr.InsertSketch True
    Dim k As Long
    Dim xc As Double
    Dim yBase As Double, yTip As Double
    yBase = -s * (JAW_RAIL_W / 2#)
    yTip = yBase - s * toothH

    For k = -4 To 4
        xc = k * pitch
        skMgr.CreateLine xc - pitch * 0.35, yBase, 0, xc - pitch * 0.16, yTip, 0
        skMgr.CreateLine xc - pitch * 0.16, yTip, 0, xc + pitch * 0.16, yTip, 0
        skMgr.CreateLine xc + pitch * 0.16, yTip, 0, xc + pitch * 0.35, yBase, 0
        skMgr.CreateLine xc + pitch * 0.35, yBase, 0, xc - pitch * 0.35, yBase, 0
    Next k
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, JAW_RAIL_H, True

    ' 3. Downward parallel finger attached to outer end of slider
    Dim endX As Double
    endX = s * (JAW_RACK_L / 2# - JAW_FINGER_W / 2#)
    swModel.Extension.SelectByID2 "", "FACE", endX, 0, 0, False, 0, Nothing, 0
    skMgr.InsertSketch True
    skMgr.CreateCenterRectangle endX, 0, 0, JAW_FINGER_W / 2#, JAW_FINGER_T / 2#, 0
    skMgr.InsertSketch True
    DoExtrudeBoss swModel, JAW_FINGER_L, False

    SaveAndClosePart swApp, swModel, outDir & fileName
End Sub
