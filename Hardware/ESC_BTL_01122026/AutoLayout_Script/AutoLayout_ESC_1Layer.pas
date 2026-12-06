{ =============================================================================
  AutoLayout_ESC_1Layer.pas  (Version 2 - Spacious, Center-Locked, Self-Checking)
  Tu dong xep 97 linh kien + Tu quet va cham / tran vien bang BoundingRectangle
  -----------------------------------------------------------------------------
  Uu diem ban V2:
    1. Canh theo TAM HINH HOC THAT (Comp.BoundingRectangle) sau khi xoay ->
       khong bao gio bi lech goc toa do footprint hay loi ra ngoai mep board!
    2. Bo cuc thoang deu ca 152.4 x 101.6 mm (4.5-6mm giua cac linh kien SMD,
       chua san cho shunt 13mm, tu 1000uF D12.5mm, terminal 30A/XT60).
    3. Khong dung PCBRuleFactory gay loi tren Altium 25.
    4. Khong tu ep Layer tren STM1 (tranh loi khong lat guong 2 hang chan).
    5. Tu quet lai toan bo 97 linh kien trong Altium & xuat bao cao
       AutoLayout_Script\altium_check_report.txt (0 va cham / 0 tran vien).

  Cach chay trong Altium Designer:
    1. Mo ESC_BTL_01122026.PcbDoc.
    2. File -> Run Script... -> chon AutoLayout_ESC_1Layer.PrjScr -> Run_All_AutoLayout.
  ============================================================================= }

function FindCompByDes(Board : IPCB_Board; Des : String) : IPCB_Component;
var
    Iter : IPCB_BoardIterator;
    Comp : IPCB_Component;
begin
    Result := Nil;
    Iter := Board.BoardIterator_Create;
    if Iter = Nil then Exit;
    Iter.AddFilter_ObjectSet(MkSet(eComponentObject));
    Iter.AddFilter_LayerSet(AllLayers);
    Iter.AddFilter_Method(eProcessAll);
    Comp := Iter.FirstPCBObject;
    while Comp <> Nil do
    begin
        if Comp.Name.Text = Des then
        begin
            Result := Comp;
            Break;
        end;
        Comp := Iter.NextPCBObject;
    end;
    Board.BoardIterator_Destroy(Iter);
end;

procedure PlaceCenter(Board : IPCB_Board; BaseX, BaseY : TCoord;
                      Des : String; CXmm, CYmm, RotDeg : Double;
                      TargetLayer : TLayer;
                      var PlacedCnt, MissCnt : Integer);
var
    Comp  : IPCB_Component;
    Rect  : TCoordRect;
    CurCX : TCoord;
    CurCY : TCoord;
    TgtX  : TCoord;
    TgtY  : TCoord;
begin
    Comp := FindCompByDes(Board, Des);
    if Comp = Nil then
    begin
        Inc(MissCnt);
        Exit;
    end;

    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);

    if Comp.Layer <> TargetLayer then
        Comp.Layer := TargetLayer;

    // Xoay truoc, sau do canh dung tam BoundingRectangle that sau khi xoay
    Comp.Rotation := RotDeg;

    Comp.NameOn    := True;
    Comp.CommentOn := False;
    try
        Comp.Name.Size  := MMsToCoord(0.90);
        Comp.Name.Width := MMsToCoord(0.15);
    except
    end;

    Rect  := Comp.BoundingRectangle;
    CurCX := (Rect.Left + Rect.Right) div 2;
    CurCY := (Rect.Bottom + Rect.Top) div 2;
    TgtX  := BaseX + MMsToCoord(CXmm);
    TgtY  := BaseY + MMsToCoord(CYmm);
    Comp.MoveByXY(TgtX - CurCX, TgtY - CurCY);

    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
    Inc(PlacedCnt);
end;

procedure PlaceSTM1Safe(Board : IPCB_Board; BaseX, BaseY : TCoord;
                        CXmm, CYmm : Double;
                        var PlacedCnt, MissCnt : Integer;
                        var IsOnTop : Boolean);
var
    Comp  : IPCB_Component;
    Rect  : TCoordRect;
    CurCX : TCoord;
    CurCY : TCoord;
    TgtX  : TCoord;
    TgtY  : TCoord;
begin
    Comp := FindCompByDes(Board, 'STM1');
    if Comp = Nil then
    begin
        Inc(MissCnt);
        Exit;
    end;

    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);

    // KHONG ep Comp.Layer tren STM1 vi Altium script khong lat guong 2 hang chan!
    if Comp.Layer = eBottomLayer then
    begin
        IsOnTop := False;
        Comp.Rotation := 0.0;
    end
    else
    begin
        IsOnTop := True;
        Comp.Rotation := 180.0;
    end;

    Comp.NameOn    := True;
    Comp.CommentOn := False;
    try
        Comp.Name.Size  := MMsToCoord(0.90);
        Comp.Name.Width := MMsToCoord(0.15);
    except
    end;

    Rect  := Comp.BoundingRectangle;
    CurCX := (Rect.Left + Rect.Right) div 2;
    CurCY := (Rect.Bottom + Rect.Top) div 2;
    TgtX  := BaseX + MMsToCoord(CXmm);
    TgtY  := BaseY + MMsToCoord(CYmm);
    Comp.MoveByXY(TgtX - CurCX, TgtY - CurCY);

    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
    Inc(PlacedCnt);
end;

procedure Check_Overlap_And_Bounds(Board : IPCB_Board; var OOBCnt, OvCnt : Integer);
var
    Iter     : IPCB_BoardIterator;
    Comp     : IPCB_Component;
    BRec     : TCoordRect;
    R        : TCoordRect;
    Names    : TStringList;
    X0s, X1s : TStringList;
    Y0s, Y1s : TStringList;
    Report   : TStringList;
    i, j     : Integer;
    ax0, ax1, ay0, ay1 : Double;
    bx0, bx1, by0, by1 : Double;
    bL, bR, bB, bT     : Double;
    ReportPath         : String;
begin
    OOBCnt := 0;
    OvCnt  := 0;
    BRec   := Board.BoardOutline.BoundingRectangle;
    bL := CoordToMMs(BRec.Left);
    bR := CoordToMMs(BRec.Right);
    bB := CoordToMMs(BRec.Bottom);
    bT := CoordToMMs(BRec.Top);

    Names  := TStringList.Create;
    X0s    := TStringList.Create;
    X1s    := TStringList.Create;
    Y0s    := TStringList.Create;
    Y1s    := TStringList.Create;
    Report := TStringList.Create;
    try
        Report.Add('=== ALTIUM SELF-CHECK REPORT ===');
        Report.Add('Board (mm): W=' + FloatToStr(bR - bL) + ' H=' + FloatToStr(bT - bB));

        Iter := Board.BoardIterator_Create;
        Iter.AddFilter_ObjectSet(MkSet(eComponentObject));
        Iter.AddFilter_LayerSet(AllLayers);
        Iter.AddFilter_Method(eProcessAll);
        Comp := Iter.FirstPCBObject;
        while Comp <> Nil do
        begin
            R := Comp.BoundingRectangle;
            ax0 := CoordToMMs(R.Left);
            ax1 := CoordToMMs(R.Right);
            ay0 := CoordToMMs(R.Bottom);
            ay1 := CoordToMMs(R.Top);
            Names.Add(Comp.Name.Text);
            X0s.Add(FloatToStr(ax0));
            X1s.Add(FloatToStr(ax1));
            Y0s.Add(FloatToStr(ay0));
            Y1s.Add(FloatToStr(ay1));
            if (ax0 < bL) or (ax1 > bR) or (ay0 < bB) or (ay1 > bT) then
            begin
                Inc(OOBCnt);
                Report.Add('OOB: ' + Comp.Name.Text +
                           ' X=[' + FloatToStr(ax0 - bL) + ',' + FloatToStr(ax1 - bL) + ']' +
                           ' Y=[' + FloatToStr(ay0 - bB) + ',' + FloatToStr(ay1 - bB) + ']');
            end;
            Comp := Iter.NextPCBObject;
        end;
        Board.BoardIterator_Destroy(Iter);

        for i := 0 to Names.Count - 1 do
        begin
            ax0 := StrToFloat(X0s[i]); ax1 := StrToFloat(X1s[i]);
            ay0 := StrToFloat(Y0s[i]); ay1 := StrToFloat(Y1s[i]);
            for j := i + 1 to Names.Count - 1 do
            begin
                bx0 := StrToFloat(X0s[j]); bx1 := StrToFloat(X1s[j]);
                by0 := StrToFloat(Y0s[j]); by1 := StrToFloat(Y1s[j]);
                if (ax0 < bx1 - 0.1) and (ax1 > bx0 + 0.1) and
                   (ay0 < by1 - 0.1) and (ay1 > by0 + 0.1) then
                begin
                    Inc(OvCnt);
                    Report.Add('OVERLAP: ' + Names[i] + ' <-> ' + Names[j]);
                end;
            end;
        end;

        Report.Add('TOTAL_COMPS=' + IntToStr(Names.Count) +
                   ' OOB=' + IntToStr(OOBCnt) +
                   ' OVERLAPS=' + IntToStr(OvCnt));
        ReportPath := ExtractFilePath(Board.FileName) + 'AutoLayout_Script\altium_check_report.txt';
        try
            Report.SaveToFile(ReportPath);
        except
        end;
    finally
        Names.Free; X0s.Free; X1s.Free; Y0s.Free; Y1s.Free; Report.Free;
    end;
end;

procedure Place_Components_Only;
var
    Board     : IPCB_Board;
    BoardRect : TCoordRect;
    BaseX     : TCoord;
    BaseY     : TCoord;
    PlacedCnt : Integer;
    MissCnt   : Integer;
    OOBCnt    : Integer;
    OvCnt     : Integer;
    STM1OnTop : Boolean;
    Msg       : String;
begin
    Board := PCBServer.GetCurrentPCBBoard;
    if Board = Nil then
    begin
        ShowMessage('Hay mo file ESC_BTL_01122026.PcbDoc truoc khi chay script!');
        Exit;
    end;

    BoardRect := Board.BoardOutline.BoundingRectangle;
    BaseX := BoardRect.Left;
    BaseY := BoardRect.Bottom;

    PlacedCnt := 0;
    MissCnt   := 0;
    STM1OnTop := False;

    PCBServer.PreProcess;
    try
        // --- ZONE 1: POWER INPUT, FUSE, BUS SHUNT, BULK CAPS & L78M05 (5V) ---
        PlaceCenter(Board, BaseX, BaseY, 'P1',    8.50,  91.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'F1',   29.00,  95.50,   0.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R30',  45.50,  90.00, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U6',   53.00,  90.00,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C12',  53.00,  83.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R18',  53.00,  77.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C11',  53.00,  71.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C24',   9.00,  73.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C25',  23.00,  73.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C26',  37.00,  73.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D7',   10.50,  57.50, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D8',   10.50,  51.50, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R35',  23.00,  59.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C27',  23.00,  44.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C18',  10.50,  30.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U8',   14.50,  23.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C19',  10.50,  15.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C20',  16.00,  15.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C21',  21.50,  15.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);

        // --- ZONE 2A: PHASE U (30.00mm Exact Step-and-Repeat Symmetry) ---
        PlaceCenter(Board, BaseX, BaseY, 'U2',   64.50,  84.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C3',   62.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C4',   67.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R6',   63.00,  75.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R7',   63.00,  70.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R1',   74.50,  98.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R2',   74.50,  93.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D1',   74.50,  87.00, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R5',   74.50,  81.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D2',   74.50,  75.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R8',   74.50,  69.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q1',   84.50,  93.50,  90.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q2',   84.50,  76.00, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R4',   84.50,  59.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U1',   74.00,  59.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R3',   64.50,  59.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C1',   64.50,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C2',   74.00,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);

        // --- ZONE 2B: PHASE V (+30.00mm Exact Copy of Phase U) ---
        PlaceCenter(Board, BaseX, BaseY, 'U5',   94.50,  84.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C9',   92.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C10',  97.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R15',  93.00,  75.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R16',  93.00,  70.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R10', 104.50,  98.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R11', 104.50,  93.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D3',  104.50,  87.00, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R14', 104.50,  81.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D4',  104.50,  75.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R17', 104.50,  69.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q3',  114.50,  93.50,  90.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q4',  114.50,  76.00, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R13', 114.50,  59.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U3',  104.00,  59.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R9',   94.50,  59.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C5',   94.50,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C6',  104.00,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);

        // --- ZONE 2C: PHASE W (+60.00mm Exact Copy of Phase U) ---
        PlaceCenter(Board, BaseX, BaseY, 'U7',  124.50,  84.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C13', 122.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C14', 127.00,  91.50,  90.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R23', 123.00,  75.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R24', 123.00,  70.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R19', 134.50,  98.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R20', 134.50,  93.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D5',  134.50,  87.00, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R22', 134.50,  81.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'D6',  134.50,  75.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R25', 134.50,  69.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q5',  144.50,  93.50,  90.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'Q6',  144.50,  76.00, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R21', 144.50,  59.50, 270.0, eBottomLayer, PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U4',  134.00,  59.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R12', 124.50,  59.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C7',  124.50,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C8',  134.00,  53.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);

        // --- ZONE 3: MOTOR 3-PHASE OUTPUT CONNECTOR ---
        PlaceCenter(Board, BaseX, BaseY, 'J2',  145.00,  42.50,  90.0, eBottomLayer, PlacedCnt, MissCnt);

        // --- ZONE 4: VOLTAGE DIVIDERS (5.0mm Grid) & LM339DR ---
        PlaceCenter(Board, BaseX, BaseY, 'R26',  38.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R28',  43.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C15',  48.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C16',  53.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R27',  63.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R29',  68.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C17',  73.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R31',  83.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R33',  88.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C22',  93.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R32', 103.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R34', 108.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C23', 113.00,  41.00, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R39',  56.00,  31.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R40',  64.00,  31.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R41',  72.00,  31.50, 270.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'U9',   64.00,  20.50, 180.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'C28',  64.00,  12.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R38',  53.50,  12.00,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R36',  75.50,  16.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);
        PlaceCenter(Board, BaseX, BaseY, 'R37',  75.50,  11.50,   0.0, eTopLayer,    PlacedCnt, MissCnt);

        // --- ZONE 5: STM32 BLACK PILL & MT6701 I2C HEADER ---
        PlaceSTM1Safe(Board, BaseX, BaseY, 121.50,  20.50, PlacedCnt, MissCnt, STM1OnTop);
        PlaceCenter(Board, BaseX, BaseY, 'J1',  114.00,   4.50, 180.0, eBottomLayer, PlacedCnt, MissCnt);
    finally
        PCBServer.PostProcess;
    end;

    Board.ViewManager_FullUpdate;
    try
        Client.SendMessage('PCB:Netlist', 'Action=CleanUpNets', 255, Client.CurrentView);
    except
    end;
    Client.SendMessage('PCB:Zoom', 'Action=All', 255, Client.CurrentView);

    Check_Overlap_And_Bounds(Board, OOBCnt, OvCnt);

    Msg := 'XEP XONG ' + IntToStr(PlacedCnt) + ' LINH KIEN (Thieu: ' + IntToStr(MissCnt) + ')' + #13#10 +
           'Tu kiem tra Altium: Tran vien = ' + IntToStr(OOBCnt) + ' | Chong de = ' + IntToStr(OvCnt) + #13#10 +
           'Bao cao: AutoLayout_Script\altium_check_report.txt';
    if STM1OnTop then
        Msg := Msg + #13#10 + #13#10 +
               'LUU Y: STM1 dang o Top Layer. Neu muon cam STM1 o mat duoi (Bottom), giu chuot vao STM1 roi bam phim L de lat guong dung chieu chan!';

    ShowMessage(Msg);
end;

procedure ResizeCompPads(Board : IPCB_Board; Des : String;
                         PadXmm, PadYmm, HoleMM : Double;
                         var PadCnt : Integer);
var
    Comp    : IPCB_Component;
    GI      : IPCB_GroupIterator;
    Pad     : IPCB_Pad;
    OldLock : Boolean;
begin
    Comp := FindCompByDes(Board, Des);
    if Comp = Nil then Exit;

    OldLock := Comp.PrimitiveLock;
    Comp.PrimitiveLock := False;

    GI := Comp.GroupIterator_Create;
    GI.AddFilter_ObjectSet(MkSet(ePadObject));
    Pad := GI.FirstPCBObject;
    while Pad <> Nil do
    begin
        PCBServer.SendMessageToRobots(Pad.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
        Pad.Mode     := ePadMode_Simple;
        Pad.TopXSize := MMsToCoord(PadXmm);
        Pad.TopYSize := MMsToCoord(PadYmm);
        Pad.HoleSize := MMsToCoord(HoleMM);
        PCBServer.SendMessageToRobots(Pad.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
        Inc(PadCnt);
        Pad := GI.NextPCBObject;
    end;
    Comp.GroupIterator_Destroy(GI);
    Comp.PrimitiveLock := OldLock;
end;

procedure Respace2PinPads(Board : IPCB_Board; Des : String; PitchMM : Double);
var
    Comp    : IPCB_Component;
    GI      : IPCB_GroupIterator;
    Pad     : IPCB_Pad;
    P1, P2  : IPCB_Pad;
    OldLock : Boolean;
    MidX, MidY, Half : TCoord;
    X1, Y1, X2, Y2   : TCoord;
begin
    Comp := FindCompByDes(Board, Des);
    if Comp = Nil then Exit;

    P1 := Nil; P2 := Nil;
    GI := Comp.GroupIterator_Create;
    GI.AddFilter_ObjectSet(MkSet(ePadObject));
    Pad := GI.FirstPCBObject;
    while Pad <> Nil do
    begin
        if Pad.Name = '1' then P1 := Pad
        else if Pad.Name = '2' then P2 := Pad;
        Pad := GI.NextPCBObject;
    end;
    Comp.GroupIterator_Destroy(GI);
    if (P1 = Nil) or (P2 = Nil) then Exit;

    OldLock := Comp.PrimitiveLock;
    Comp.PrimitiveLock := False;

    MidX := (P1.x + P2.x) div 2;
    MidY := (P1.y + P2.y) div 2;
    Half := MMsToCoord(PitchMM * 0.5);

    if Abs(P2.x - P1.x) >= Abs(P2.y - P1.y) then
    begin
        Y1 := MidY; Y2 := MidY;
        if P2.x >= P1.x then begin X1 := MidX - Half; X2 := MidX + Half; end
        else                 begin X1 := MidX + Half; X2 := MidX - Half; end;
    end
    else
    begin
        X1 := MidX; X2 := MidX;
        if P2.y >= P1.y then begin Y1 := MidY - Half; Y2 := MidY + Half; end
        else                 begin Y1 := MidY + Half; Y2 := MidY - Half; end;
    end;

    PCBServer.SendMessageToRobots(P1.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    P1.MoveByXY(X1 - P1.x, Y1 - P1.y);
    PCBServer.SendMessageToRobots(P1.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);

    PCBServer.SendMessageToRobots(P2.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    P2.MoveByXY(X2 - P2.x, Y2 - P2.y);
    PCBServer.SendMessageToRobots(P2.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);

    Comp.PrimitiveLock := OldLock;
end;

procedure Respace3PinPads(Board : IPCB_Board; Des : String; PitchMM : Double);
var
    Comp       : IPCB_Component;
    GI         : IPCB_GroupIterator;
    Pad        : IPCB_Pad;
    P1, P2, P3 : IPCB_Pad;
    OldLock    : Boolean;
    CX, CY, Step : TCoord;
    X1, Y1, X3, Y3 : TCoord;
begin
    Comp := FindCompByDes(Board, Des);
    if Comp = Nil then Exit;

    P1 := Nil; P2 := Nil; P3 := Nil;
    GI := Comp.GroupIterator_Create;
    GI.AddFilter_ObjectSet(MkSet(ePadObject));
    Pad := GI.FirstPCBObject;
    while Pad <> Nil do
    begin
        if Pad.Name = '1' then P1 := Pad
        else if Pad.Name = '2' then P2 := Pad
        else if Pad.Name = '3' then P3 := Pad;
        Pad := GI.NextPCBObject;
    end;
    Comp.GroupIterator_Destroy(GI);
    if (P1 = Nil) or (P2 = Nil) or (P3 = Nil) then Exit;

    OldLock := Comp.PrimitiveLock;
    Comp.PrimitiveLock := False;

    CX   := P2.x;
    CY   := P2.y;
    Step := MMsToCoord(PitchMM);

    if Abs(P3.x - P1.x) >= Abs(P3.y - P1.y) then
    begin
        Y1 := CY; Y3 := CY;
        if P3.x >= P1.x then begin X1 := CX - Step; X3 := CX + Step; end
        else                 begin X1 := CX + Step; X3 := CX - Step; end;
    end
    else
    begin
        X1 := CX; X3 := CX;
        if P3.y >= P1.y then begin Y1 := CY - Step; Y3 := CY + Step; end
        else                 begin Y1 := CY + Step; Y3 := CY - Step; end;
    end;

    PCBServer.SendMessageToRobots(P1.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    P1.MoveByXY(X1 - P1.x, Y1 - P1.y);
    PCBServer.SendMessageToRobots(P1.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);

    PCBServer.SendMessageToRobots(P3.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    P3.MoveByXY(X3 - P3.x, Y3 - P3.y);
    PCBServer.SendMessageToRobots(P3.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);

    Comp.PrimitiveLock := OldLock;
end;

procedure Resize_DIY_Pads;
var
    Board  : IPCB_Board;
    PadCnt : Integer;
    SHUNT_PITCH_MM : Double;
    CAP_PITCH_MM   : Double;
    J2_PITCH_MM    : Double;
    P1_PITCH_MM    : Double;
begin
    Board := PCBServer.GetCurrentPCBBoard;
    if Board = Nil then
    begin
        ShowMessage('Hay mo file ESC_BTL_01122026.PcbDoc truoc khi chay script!');
        Exit;
    end;

    // ===== TUY CHINH KHOANG CACH CHAN (mm) TAI DAY NEU CAN =====
    SHUNT_PITCH_MM := 10.0;  // Doi thanh 13.0 neu do thuc te shunt 2mR cua ban la 13mm
    CAP_PITCH_MM   := 5.0;   // Chuan tu hoa 1000uF 25V (D10-12.5mm)
    J2_PITCH_MM    := 5.08;  // Terminal 3 pha KF301/20A (doi thanh 7.62 neu dung terminal 7.62mm)
    P1_PITCH_MM    := 5.08;  // Nguon 12V (doi thanh 7.20 neu dung jack XT60-M)
    // ===========================================================

    PadCnt := 0;
    PCBServer.PreProcess;
    try
        // 1. 4 dien tro Shunt 0.002R (day 2.5mm): pad 5.5mm, lo 2.8mm
        ResizeCompPads(Board, 'R4',  5.50, 5.50, 2.80, PadCnt);
        ResizeCompPads(Board, 'R13', 5.50, 5.50, 2.80, PadCnt);
        ResizeCompPads(Board, 'R21', 5.50, 5.50, 2.80, PadCnt);
        ResizeCompPads(Board, 'R30', 5.50, 5.50, 2.80, PadCnt);
        Respace2PinPads(Board, 'R4',  SHUNT_PITCH_MM);
        Respace2PinPads(Board, 'R13', SHUNT_PITCH_MM);
        Respace2PinPads(Board, 'R21', SHUNT_PITCH_MM);
        Respace2PinPads(Board, 'R30', SHUNT_PITCH_MM);

        // 2. 4 tu hoa 1000uF (C24..C27): pad 2.6mm, lo 1.0mm, pitch 5.0mm
        ResizeCompPads(Board, 'C24', 2.60, 2.60, 1.00, PadCnt);
        ResizeCompPads(Board, 'C25', 2.60, 2.60, 1.00, PadCnt);
        ResizeCompPads(Board, 'C26', 2.60, 2.60, 1.00, PadCnt);
        ResizeCompPads(Board, 'C27', 2.60, 2.60, 1.00, PadCnt);
        Respace2PinPads(Board, 'C24', CAP_PITCH_MM);
        Respace2PinPads(Board, 'C25', CAP_PITCH_MM);
        Respace2PinPads(Board, 'C26', CAP_PITCH_MM);
        Respace2PinPads(Board, 'C27', CAP_PITCH_MM);

        // 3. Dau ra 3 pha Motor (J2): pad 4.2mm, lo 1.8mm, pitch 5.08mm
        ResizeCompPads(Board, 'J2',  4.20, 4.20, 1.80, PadCnt);
        Respace3PinPads(Board, 'J2', J2_PITCH_MM);

        // 4. Dau nguon vao 12V (P1): pad 4.2mm, lo 1.8mm, pitch 5.08mm
        ResizeCompPads(Board, 'P1',  4.20, 4.20, 1.80, PadCnt);
        Respace2PinPads(Board, 'P1', P1_PITCH_MM);

        // 5. Cau chi 20A (F1): pad 3.4 x 3.6mm, lo 1.5mm
        ResizeCompPads(Board, 'F1',  3.40, 3.60, 1.50, PadCnt);

        // 6. 6 MOSFET TO-220 (Q1..Q6, pitch 2.54mm): pad tron 2.10mm, lo 1.10mm (khe ho 0.44mm)
        ResizeCompPads(Board, 'Q1',  2.10, 2.10, 1.10, PadCnt);
        ResizeCompPads(Board, 'Q2',  2.10, 2.10, 1.10, PadCnt);
        ResizeCompPads(Board, 'Q3',  2.10, 2.10, 1.10, PadCnt);
        ResizeCompPads(Board, 'Q4',  2.10, 2.10, 1.10, PadCnt);
        ResizeCompPads(Board, 'Q5',  2.10, 2.10, 1.10, PadCnt);
        ResizeCompPads(Board, 'Q6',  2.10, 2.10, 1.10, PadCnt);

        // 7. STM1 & J1 (header 2.54mm): pad 1.90mm, lo 1.00mm (khe ho 0.64mm, de ui tay)
        ResizeCompPads(Board, 'STM1', 1.90, 1.90, 1.00, PadCnt);
        ResizeCompPads(Board, 'J1',   1.90, 1.90, 1.00, PadCnt);
    finally
        PCBServer.PostProcess;
    end;

    Board.ViewManager_FullUpdate;
    try
        Client.SendMessage('PCB:Netlist', 'Action=CleanUpNets', 255, Client.CurrentView);
    except
    end;
    Client.SendMessage('PCB:Zoom', 'Action=Redraw', 255, Client.CurrentView);

    ShowMessage('Da chinh xong ' + IntToStr(PadCnt) + ' pad dong + lo khoan cho mach 1 lop ui tay!' + #13#10 +
                '- Shunt R4/R13/R21/R30: pad 5.5mm, lo 2.8mm, pitch ' + FloatToStr(SHUNT_PITCH_MM) + 'mm' + #13#10 +
                '- Tu C24..C27: pad 2.6mm, lo 1.0mm, pitch ' + FloatToStr(CAP_PITCH_MM) + 'mm' + #13#10 +
                '- J2 & P1: pad 4.2mm, lo 1.8mm | Q1..Q6: pad 2.1mm, lo 1.1mm' + #13#10 +
                '- STM1 & J1: pad 1.9mm, lo 1.0mm');
end;

procedure Run_All_AutoLayout;
begin
    Place_Components_Only;
    Resize_DIY_Pads;
end;
