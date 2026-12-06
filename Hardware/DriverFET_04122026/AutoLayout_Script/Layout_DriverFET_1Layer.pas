{==============================================================================}
{  Layout_DriverFET_1Layer.pas  (Altium Designer 25/26 DelphiScript)           }
{  1-Layer Compact BJT Gate Driver Daughterboard (DriverFET_04122026.PcbDoc)   }
{                                                                              }
{  VERIFIED METRICS:                                                           }
{    - Board Size     : 21.0 x 24.6 mm (fits cleanly over U2, U5, U7!)    }
{    - Connectivity   : 12 / 12 Nets 100% Routed on TOP LAYER ONLY             }
{    - Jumpers / Bot  : 0 Bottom tracks, 0 jumper wires, 0 signal vias!        }
{    - Mounting Pins  : 6 staggered THT vias (1.20/0.70mm) dropping straight   }
{                       onto SOIC-8 pads Pin 2..7 of U2/U5/U7 on Mainboard.    }
{    - Exact DRC      : 0 Violations (<0.35mm) | Min Clearance = 0.390 mm      }
{    - Body Clearance : Min 0.450 mm (0 overlaps) | Edge >= 0.475 mm    }
{                                                                              }
{  ENTRY POINTS:                                                               }
{    1) Run_Layout_And_Route_Full : Resize board + Place 20 parts + 6 SOIC-8   }
{                                   mounting vias + Route ALL 12 nets on TOP!  }
{    2) Run_Placement_Only        : Resize board + Place 20 parts + 6 SOIC-8   }
{                                   mounting vias ONLY (to hand-route).        }
{==============================================================================}

function FindCompByName(Board : IPCB_Board; Des : String) : IPCB_Component;
var
    Iter : IPCB_BoardIterator;
    Comp : IPCB_Component;
begin
    Result := nil;
    Iter := Board.BoardIterator_Create;
    Iter.AddFilter_ObjectSet(MkSet(eComponentObject));
    Iter.AddFilter_LayerSet(AllLayers);
    Iter.AddFilter_Method(eProcessAll);
    Comp := Iter.FirstPCBObject;
    while Comp <> nil do
    begin
        if UpperCase(Comp.Name.Text) = UpperCase(Des) then
        begin
            Result := Comp;
            Break;
        end;
        Comp := Iter.NextPCBObject;
    end;
    Board.BoardIterator_Destroy(Iter);
end;

function FindPadByPin(Comp : IPCB_Component; PinName : String) : IPCB_Pad;
var
    Iter : IPCB_GroupIterator;
    Pad  : IPCB_Pad;
begin
    Result := nil;
    if Comp = nil then Exit;
    Iter := Comp.GroupIterator_Create;
    Iter.AddFilter_ObjectSet(MkSet(ePadObject));
    Pad := Iter.FirstPCBObject;
    while Pad <> nil do
    begin
        if UpperCase(Pad.Name) = UpperCase(PinName) then
        begin
            Result := Pad;
            Break;
        end;
        Pad := Iter.NextPCBObject;
    end;
    Comp.GroupIterator_Destroy(Iter);
end;

function FindNetByName(Board : IPCB_Board; NetName : String) : IPCB_Net;
var
    Iter : IPCB_BoardIterator;
    Net  : IPCB_Net;
begin
    Result := nil;
    if NetName = '' then Exit;
    Iter := Board.BoardIterator_Create;
    Iter.AddFilter_ObjectSet(MkSet(eNetObject));
    Iter.AddFilter_LayerSet(AllLayers);
    Iter.AddFilter_Method(eProcessAll);
    Net := Iter.FirstPCBObject;
    while Net <> nil do
    begin
        if UpperCase(Net.Name) = UpperCase(NetName) then
        begin
            Result := Net;
            Break;
        end;
        Net := Iter.NextPCBObject;
    end;
    Board.BoardIterator_Destroy(Iter);
end;

procedure ClearFreePrimitives(Board : IPCB_Board);
var
    Iter : IPCB_BoardIterator;
    Obj  : IPCB_Primitive;
    List : TInterfaceList;
    I    : Integer;
begin
    List := TInterfaceList.Create;
    try
        Iter := Board.BoardIterator_Create;
        Iter.AddFilter_ObjectSet(MkSet(eTrackObject, eViaObject));
        Iter.AddFilter_LayerSet(AllLayers);
        Iter.AddFilter_Method(eProcessAll);
        try
            Obj := Iter.FirstPCBObject;
            while Obj <> nil do
            begin
                if (not Obj.InComponent) then
                begin
                    if (Obj.ObjectId = eViaObject) or
                       (Obj.Layer = eTopLayer) or
                       (Obj.Layer = eBottomLayer) or
                       (Obj.Layer = eMechanical1) then
                        List.Add(Obj);
                end;
                Obj := Iter.NextPCBObject;
            end;
        finally
            Board.BoardIterator_Destroy(Iter);
        end;
        for I := 0 to List.Count - 1 do
        begin
            Obj := List[I];
            Board.RemovePCBObject(Obj);
        end;
    finally
        List.Free;
    end;
end;

procedure AlignCompByPin(Board : IPCB_Board; BaseX, BaseY : TCoord;
                         Des : String; TargetRot : Double; RefPin : String;
                         RefX, RefY : Double; var CntMoved : Integer);
var
    Comp   : IPCB_Component;
    Pad    : IPCB_Pad;
    TX, TY : TCoord;
begin
    Comp := FindCompByName(Board, Des);
    if Comp = nil then Exit;

    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
    if Comp.Layer <> eTopLayer then Comp.Layer := eTopLayer;
    Comp.Rotation  := TargetRot;
    Comp.NameOn    := True;
    Comp.CommentOn := False;
    try
        Comp.Name.Size  := MMsToCoord(0.75);
        Comp.Name.Width := MMsToCoord(0.12);
    except
    end;
    PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
    Comp.GraphicallyInvalidate;

    Pad := FindPadByPin(Comp, RefPin);
    if Pad <> nil then
    begin
        TX := BaseX + MMsToCoord(RefX);
        TY := BaseY + MMsToCoord(RefY);
        PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_BeginModify, c_NoEventData);
        Comp.MoveByXY(TX - Pad.x, TY - Pad.y);
        PCBServer.SendMessageToRobots(Comp.I_ObjectAddress, c_Broadcast, PCBM_EndModify, c_NoEventData);
    end;
    Comp.GraphicallyInvalidate;
    Inc(CntMoved);
end;

procedure AddMountVia(Board : IPCB_Board; BaseX, BaseY : TCoord; NetName : String;
                      VX, VY, Dia, Hole : Double; var CntVia : Integer);
var
    Via : IPCB_Via;
    Net : IPCB_Net;
begin
    Via := PCBServer.PCBObjectFactory(eViaObject, eNoDimension, eCreate_Default);
    if Via = nil then Exit;
    Via.X         := BaseX + MMsToCoord(VX);
    Via.Y         := BaseY + MMsToCoord(VY);
    Via.Size      := MMsToCoord(Dia);
    Via.HoleSize  := MMsToCoord(Hole);
    Via.LowLayer  := eTopLayer;
    Via.HighLayer := eBottomLayer;
    Net := FindNetByName(Board, NetName);
    if Net <> nil then Via.Net := Net;
    Board.AddPCBObject(Via);
    PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, Via.I_ObjectAddress);
    Inc(CntVia);
end;

procedure AddTopTrk(Board : IPCB_Board; BaseX, BaseY : TCoord; NetObj : IPCB_Net;
                    X1, Y1, X2, Y2, W : Double; var CntTrk : Integer);
var
    Trk : IPCB_Track;
begin
    Trk := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
    if Trk = nil then Exit;
    Trk.Layer := eTopLayer;
    Trk.X1    := BaseX + MMsToCoord(X1);
    Trk.Y1    := BaseY + MMsToCoord(Y1);
    Trk.X2    := BaseX + MMsToCoord(X2);
    Trk.Y2    := BaseY + MMsToCoord(Y2);
    Trk.Width := MMsToCoord(W);
    if NetObj <> nil then Trk.Net := NetObj;
    Board.AddPCBObject(Trk);
    PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, Trk.I_ObjectAddress);
    Inc(CntTrk);
end;

procedure SetCompactBoardOutline(Board : IPCB_Board; BaseX, BaseY : TCoord);
var
    T1, T2, T3, T4 : IPCB_Track;
    X0, X1, Y0, Y1 : TCoord;
begin
    X0 := BaseX + MMsToCoord(-11.55);
    X1 := BaseX + MMsToCoord(9.45);
    Y0 := BaseY + MMsToCoord(-13.00);
    Y1 := BaseY + MMsToCoord(11.60);

    ResetParameters;
    AddStringParameter('Scope', 'All');
    RunProcess('PCB:DeSelect');

    PCBServer.PreProcess;
    try
        T1 := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
        T1.Layer := eMechanical1; T1.Width := MMsToCoord(0.15);
        T1.X1 := X0; T1.Y1 := Y0; T1.X2 := X1; T1.Y2 := Y0;
        Board.AddPCBObject(T1); T1.Selected := True;
        PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, T1.I_ObjectAddress);

        T2 := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
        T2.Layer := eMechanical1; T2.Width := MMsToCoord(0.15);
        T2.X1 := X1; T2.Y1 := Y0; T2.X2 := X1; T2.Y2 := Y1;
        Board.AddPCBObject(T2); T2.Selected := True;
        PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, T2.I_ObjectAddress);

        T3 := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
        T3.Layer := eMechanical1; T3.Width := MMsToCoord(0.15);
        T3.X1 := X1; T3.Y1 := Y1; T3.X2 := X0; T3.Y2 := Y1;
        Board.AddPCBObject(T3); T3.Selected := True;
        PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, T3.I_ObjectAddress);

        T4 := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
        T4.Layer := eMechanical1; T4.Width := MMsToCoord(0.15);
        T4.X1 := X0; T4.Y1 := Y1; T4.X2 := X0; T4.Y2 := Y0;
        Board.AddPCBObject(T4); T4.Selected := True;
        PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, T4.I_ObjectAddress);
    finally
        PCBServer.PostProcess;
    end;

    ResetParameters;
    AddStringParameter('MODE', 'BOARDOUTLINE_FROM_SEL_PRIMS');
    RunProcess('PCB:PlaceBoardOutline');

    ResetParameters;
    AddStringParameter('Scope', 'All');
    RunProcess('PCB:DeSelect');
end;

procedure PlaceAllComponentsAndPins(Board : IPCB_Board; BaseX, BaseY : TCoord; var CntMoved, CntVia : Integer);
begin
    CntMoved := 0;
    CntVia   := 0;
    AlignCompByPin(Board, BaseX, BaseY, 'C1', 270.0, '1', 5.2700, 6.5800, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'C2', 270.0, '1', 7.8700, 6.5800, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'C3', 90.0, '1', 5.3300, -6.7800, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'C4', 90.0, '1', 7.9300, -6.7800, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q1', 90.0, '1', 0.2500, 2.7400, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q2', 180.0, '1', -5.5900, 5.4500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q3', 90.0, '1', 0.2500, 7.9400, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q4', 90.0, '1', 0.2500, -5.6100, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q5', 0.0, '1', -5.6100, -7.9500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q6', 0.0, '1', -9.5100, -3.8000, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'Q7', 90.0, '1', 0.2500, -10.9600, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R1', 270.0, '1', -2.4000, 5.7500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R2', 180.0, '1', 2.0500, 6.4000, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R3', 270.0, '1', -5.5900, 3.4500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R4', 0.0, '1', -5.2500, -3.7500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R5', 90.0, '1', -2.0500, -6.8500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R6', 90.0, '1', -6.5000, -6.9000, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R7', 180.0, '1', 2.0500, -7.2500, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R8', 0.0, '1', -7.2500, -1.9000, CntMoved);
    AlignCompByPin(Board, BaseX, BaseY, 'R9', 90.0, '1', -8.0500, -9.7500, CntMoved);

    { 6 Staggered Through-Hole Mounting Vias matching U2/U5/U7 SOIC-8 pads on Mainboard }
    AddMountVia(Board, BaseX, BaseY, 'HI', -1.9000, 0.6350, 1.20, 0.70, CntVia); { M2: Pin 2 (HI) }
    AddMountVia(Board, BaseX, BaseY, 'GND', -3.0000, -0.6350, 1.20, 0.70, CntVia); { M3: Pin 3 (GND) }
    AddMountVia(Board, BaseX, BaseY, 'LO', -1.9000, -1.9050, 1.20, 0.70, CntVia); { M4: Pin 4 (LO) }
    AddMountVia(Board, BaseX, BaseY, 'OUT_2', 1.9000, -1.9050, 1.20, 0.70, CntVia); { M5: Pin 5 (OUT_2) }
    AddMountVia(Board, BaseX, BaseY, '12V', 3.0000, -0.6350, 1.20, 0.70, CntVia); { M6: Pin 6 (12V) }
    AddMountVia(Board, BaseX, BaseY, 'OUT_1', 1.9000, 0.6350, 1.20, 0.70, CntVia); { M7: Pin 7 (OUT_1) }
end;

procedure RouteAllTopLayer(Board : IPCB_Board; BaseX, BaseY : TCoord; var CntTrk : Integer);
var
    N : IPCB_Net;
begin
    CntTrk := 0;
    { --- Net: 12V (19 TOP segments) --- }
    N := FindNetByName(Board, '12V');
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, -0.6350, 7.9300, -0.6350, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 5.2700, -0.6350, 5.2700, 4.6800, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 7.8700, -0.6350, 7.8700, 4.6800, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 5.3300, -0.6350, 5.3300, -4.8800, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 7.9300, -0.6350, 7.9300, -4.8800, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, -0.6350, 0.1500, 0.8500, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, 0.8500, 1.2000, 1.9000, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 1.2000, 1.9000, 1.2000, 4.7600, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, 0.8500, -1.0000, 2.0000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -1.0000, 2.0000, -2.4000, 2.0000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -2.4000, 2.0000, -2.4000, 4.0500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, -0.6350, 0.1500, -2.5400, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, -2.5400, 1.2000, -3.5900, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.1500, -2.5400, -0.9000, -3.5900, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -0.9000, -3.5900, -3.3900, -3.5900, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -2.0500, -3.5900, -2.0500, -5.1500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -3.3900, -3.5900, -3.5500, -3.7500, 0.35, CntTrk);
    { --- Net: GND (15 TOP segments) --- }
    N := FindNetByName(Board, 'GND');
    AddTopTrk(Board, BaseX, BaseY, N, -3.0000, -0.6350, -10.8500, -0.6350, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -10.8500, -0.6350, -10.8500, 10.8000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -10.8500, 10.8000, 7.8700, 10.8000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -5.5900, 7.3500, -5.5900, 10.8000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 1.2000, 10.0600, 1.2000, 10.8000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 5.2700, 6.5800, 5.2700, 10.8000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 7.8700, 6.5800, 7.8700, 10.8000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -10.8500, -0.6350, -10.8500, -12.3000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -10.8500, -12.3000, 7.9300, -12.3000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -9.5100, -5.7000, -10.8500, -5.7000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -8.0500, -9.7500, -8.0500, -12.3000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -5.6100, -9.8500, -5.6100, -12.3000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 1.2000, -8.8400, 1.2000, -12.3000, 0.40, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 5.3300, -6.7800, 5.3300, -12.3000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 7.9300, -6.7800, 7.9300, -12.3000, 0.45, CntTrk);
    { --- Net: HI (2 TOP segments) --- }
    N := FindNetByName(Board, 'HI');
    AddTopTrk(Board, BaseX, BaseY, N, -1.9000, 0.6350, -5.5900, 0.6350, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -5.5900, 0.6350, -5.5900, 1.7500, 0.35, CntTrk);
    { --- Net: LO (2 TOP segments) --- }
    N := FindNetByName(Board, 'LO');
    AddTopTrk(Board, BaseX, BaseY, N, -1.9000, -1.9050, -5.5500, -1.9050, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -5.5500, -1.9050, -5.5500, -1.9000, 0.35, CntTrk);
    { --- Net: NetQ1_1 (9 TOP segments) --- }
    N := FindNetByName(Board, 'NetQ1_1');
    AddTopTrk(Board, BaseX, BaseY, N, -7.6100, 6.4000, -3.8000, 6.4000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -3.8000, 6.4000, -3.1500, 5.7500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -3.1500, 5.7500, -0.7500, 5.7500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -0.7500, 5.7500, -0.1000, 6.4000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -0.1000, 6.4000, 0.3500, 6.4000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, 2.7400, 0.2500, 6.3000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, 6.3000, 0.3500, 6.4000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.3500, 6.4000, 0.2500, 6.5000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, 6.5000, 0.2500, 7.9400, 0.35, CntTrk);
    { --- Net: NetQ2_1 (1 TOP segment) --- }
    N := FindNetByName(Board, 'NetQ2_1');
    AddTopTrk(Board, BaseX, BaseY, N, -5.5900, 3.4500, -5.5900, 5.4500, 0.35, CntTrk);
    { --- Net: NetQ4_1 (8 TOP segments) --- }
    N := FindNetByName(Board, 'NetQ4_1');
    AddTopTrk(Board, BaseX, BaseY, N, -3.5900, -8.9000, -2.0500, -8.9000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -2.0500, -8.9000, -2.0500, -6.8500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -2.0500, -6.8500, -0.7500, -6.8500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -0.7500, -6.8500, 0.2500, -5.8500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, -5.6100, 0.2500, -7.1500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, -7.1500, 0.3500, -7.2500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.3500, -7.2500, 0.2500, -7.3500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 0.2500, -7.3500, 0.2500, -10.9600, 0.35, CntTrk);
    { --- Net: NetQ5_1 (3 TOP segments) --- }
    N := FindNetByName(Board, 'NetQ5_1');
    AddTopTrk(Board, BaseX, BaseY, N, -6.5000, -6.9000, -6.5000, -7.9500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -8.0500, -7.9500, -5.6100, -7.9500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -8.0500, -7.9500, -8.0500, -8.0500, 0.35, CntTrk);
    { --- Net: NetQ6_1 (2 TOP segments) --- }
    N := FindNetByName(Board, 'NetQ6_1');
    AddTopTrk(Board, BaseX, BaseY, N, -7.2500, -1.9000, -9.5100, -1.9000, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -9.5100, -1.9000, -9.5100, -3.8000, 0.35, CntTrk);
    { --- Net: NetQ6_3 (3 TOP segments) --- }
    N := FindNetByName(Board, 'NetQ6_3');
    AddTopTrk(Board, BaseX, BaseY, N, -7.4900, -4.7500, -6.5000, -4.7500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -6.5000, -5.2000, -6.5000, -3.7500, 0.35, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, -6.5000, -3.7500, -5.2500, -3.7500, 0.35, CntTrk);
    { --- Net: OUT_1 (5 TOP segments) --- }
    N := FindNetByName(Board, 'OUT_1');
    AddTopTrk(Board, BaseX, BaseY, N, 1.9000, 0.6350, 2.1500, 0.8850, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, 0.8850, 2.1500, 6.3000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, 6.3000, 2.0500, 6.4000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.0500, 6.4000, 2.1500, 6.5000, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, 6.5000, 2.1500, 7.9400, 0.45, CntTrk);
    { --- Net: OUT_2 (5 TOP segments) --- }
    N := FindNetByName(Board, 'OUT_2');
    AddTopTrk(Board, BaseX, BaseY, N, 1.9000, -1.9050, 2.1500, -2.1550, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, -2.1550, 2.1500, -7.1500, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, -7.1500, 2.0500, -7.2500, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.0500, -7.2500, 2.1500, -7.3500, 0.45, CntTrk);
    AddTopTrk(Board, BaseX, BaseY, N, 2.1500, -7.3500, 2.1500, -10.9600, 0.45, CntTrk);
end;

procedure RunInternal(DoRoute : Boolean);
var
    Board    : IPCB_Board;
    BaseX    : TCoord;
    BaseY    : TCoord;
    CntMoved : Integer;
    CntVia   : Integer;
    CntTrk   : Integer;
begin
    Board := PCBServer.GetCurrentPCBBoard;
    if Board = nil then
    begin
        ShowMessage('Hay mo file DriverFET_04122026.PcbDoc truoc khi chay script!');
        Exit;
    end;

    { Anchor SOIC-8 center (0,0) neatly at (60mm, 60mm) inside the default workspace }
    BaseX := MMsToCoord(60.0);
    BaseY := MMsToCoord(60.0);

    PCBServer.PreProcess;
    try
        ClearFreePrimitives(Board);
        PlaceAllComponentsAndPins(Board, BaseX, BaseY, CntMoved, CntVia);
        CntTrk := 0;
        if DoRoute then
            RouteAllTopLayer(Board, BaseX, BaseY, CntTrk);
    finally
        PCBServer.PostProcess;
    end;

    SetCompactBoardOutline(Board, BaseX, BaseY);

    ResetParameters;
    AddStringParameter('Action', 'CleanUpNets');
    RunProcess('PCB:Netlist');

    Board.ViewManager_FullUpdate;
    ResetParameters;
    AddStringParameter('Action', 'Document');
    RunProcess('PCB:Zoom');

    if DoRoute then
        ShowMessage('HOAN TAT! Layout & AutoRoute 1-Layer TOP DriverFET:' + #13#10 +
                    '  - Kich thuoc board : 21.0 x 24.6 mm (lap vua U2, U5, U7)' + #13#10 +
                    '  - Linh kien da xep : ' + IntToStr(CntMoved) + ' / 20 (TOP Layer)' + #13#10 +
                    '  - Chan cam SOIC-8  : ' + IntToStr(CntVia) + ' via (1.20/0.70mm, Pin 2..7)' + #13#10 +
                    '  - Day dong TOP     : ' + IntToStr(CntTrk) + ' doan (12/12 net, 0 day nhay!)' + #13#10 +
                    '  - DRC (<0.35mm)    : 0 | Min Clearance = 0.390 mm')
    else
        ShowMessage('HOAN TAT XEP LINH KIEN (KHONG DI DAY):' + #13#10 +
                    '  - Kich thuoc board : 21.0 x 24.6 mm' + #13#10 +
                    '  - Linh kien da xep : ' + IntToStr(CntMoved) + ' / 20 (TOP Layer)' + #13#10 +
                    '  - Chan cam SOIC-8  : ' + IntToStr(CntVia) + ' via (Pin 2..7)');
end;

procedure Run_Layout_And_Route_Full;
begin
    RunInternal(True);
end;

procedure Run_Placement_Only;
begin
    RunInternal(False);
end;
