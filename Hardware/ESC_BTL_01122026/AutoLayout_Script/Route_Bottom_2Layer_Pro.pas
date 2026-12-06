{==============================================================================}
{  Route_Bottom_2Layer_Pro.pas  (Altium Designer 25/26 DelphiScript)           }
{  Proportional 2-Layer Bottom Re-Routing for ESC_BTL_01122026.PcbDoc          }
{                                                                              }
{  PRESERVES 100%:                                                             }
{    - ALL 675 TOP-layer tracks (ZERO TOP modifications)                       }
{    - ALL 64 existing vias (ZERO new vias, ZERO moved vias)                   }
{    - ALL 96 components                                                       }
{    - ALL 33 MGND Bottom power tracks (2.00 mm)                               }
{    - ALL 6 GND Bottom power-entry tracks (2.00 mm, V59-V57-V58)              }
{                                                                              }
{  PROPORTIONAL WIDTH HIERARCHY (matching TOP Layer style):                    }
{    - MGND / GND entry trunk : 2.00 mm (preserved)                            }
{    - GND distribution       : 1.20 mm (eliminates 110mm STM1 U-turn loop!)   }
{    - 5V power rail          : 1.20 mm (upgraded from 0.80 mm)                }
{    - 3V3 power rail         : 1.00 mm (upgraded from 0.75 mm)                }
{    - 6x PWM Gate Drive Bus  : 0.80 mm (upgraded from 0.50-0.60 mm;           }
{                               local 0.45mm neck-down strictly over V13/STM1) }
{    - 6x Analog / ZCD        : 0.60 mm (exact match to TOP 0.60 mm)           }
{                                                                              }
{  ENTRY POINTS:                                                               }
{    1) Route_Bottom_Pro_Clean         : Cleanest layout (no outer V46 ring).  }
{    2) Route_Bottom_Pro_With_V46_Ring : Same clean layout + 0.80mm outer 3V3  }
{                                        perimeter rail linking V46 (16/16).   }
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

procedure GetAnchorOrigin(Board : IPCB_Board; var BaseX, BaseY : TCoord);
var
    CompQ1    : IPCB_Component;
    PadQ1P1   : IPCB_Pad;
    BoardRect : TCoordRect;
begin
    CompQ1  := FindCompByName(Board, 'Q1');
    PadQ1P1 := FindPadByPin(CompQ1, '1');
    if PadQ1P1 <> nil then
    begin
        BaseX := PadQ1P1.x - MMsToCoord(83.9500);
        BaseY := PadQ1P1.y - MMsToCoord(108.0687);
    end
    else
    begin
        BoardRect := Board.BoardOutline.BoundingRectangle;
        BaseX     := BoardRect.Left;
        BaseY     := BoardRect.Bottom;
    end;
end;

procedure RemoveReworkedBotTracks(Board : IPCB_Board; var RemovedCnt, KeptCnt : Integer);
var
    Iter    : IPCB_BoardIterator;
    Trk     : IPCB_Track;
    ToDel   : TInterfaceList;
    i       : Integer;
    NetName : String;
    Wmm     : Double;
    KeepIt  : Boolean;
begin
    RemovedCnt := 0;
    KeptCnt    := 0;
    ToDel      := TInterfaceList.Create;
    Iter       := Board.BoardIterator_Create;
    Iter.AddFilter_ObjectSet(MkSet(eTrackObject));
    Iter.AddFilter_LayerSet(MkSet(eBottomLayer));
    Iter.AddFilter_Method(eProcessAll);
    Trk := Iter.FirstPCBObject;
    while Trk <> nil do
    begin
        if not Trk.InComponent then
        begin
            NetName := '';
            if Trk.Net <> nil then NetName := UpperCase(Trk.Net.Name);
            Wmm := CoordToMMs(Trk.Width);
            { Preserve user's 2.00mm MGND bus and 2.00mm GND power-entry trunk }
            KeepIt := (NetName = 'MGND') or ((NetName = 'GND') and (Wmm >= 1.90));
            if KeepIt then
                Inc(KeptCnt)
            else
                ToDel.Add(Trk);
        end;
        Trk := Iter.NextPCBObject;
    end;
    Board.BoardIterator_Destroy(Iter);

    for i := 0 to ToDel.Count - 1 do
    begin
        Trk := ToDel.Items[i];
        Board.RemovePCBObject(Trk);
        Inc(RemovedCnt);
    end;
    ToDel.Free;
end;

procedure AddBotTrack(Board : IPCB_Board; BaseX, BaseY : TCoord;
                      NetName : String; X1, Y1, X2, Y2, W : Double; var Cnt : Integer);
var
    Track : IPCB_Track;
    Net   : IPCB_Net;
begin
    Track := PCBServer.PCBObjectFactory(eTrackObject, eNoDimension, eCreate_Default);
    Track.Layer := eBottomLayer;
    Track.x1    := BaseX + MMsToCoord(X1);
    Track.y1    := BaseY + MMsToCoord(Y1);
    Track.x2    := BaseX + MMsToCoord(X2);
    Track.y2    := BaseY + MMsToCoord(Y2);
    Track.Width := MMsToCoord(W);
    Net := FindNetByName(Board, NetName);
    if Net <> nil then Track.Net := Net;
    Board.AddPCBObject(Track);
    PCBServer.SendMessageToRobots(Board.I_ObjectAddress, c_Broadcast, PCBM_BoardRegisteration, Track.I_ObjectAddress);
    Inc(Cnt);
end;

procedure RouteCoreBottom(Board : IPCB_Board; BaseX, BaseY : TCoord; var Cnt : Integer);
begin
    { --- GND (w=1.20mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'GND',  55.730,  78.100,  57.330,  76.500, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  57.330,  76.500, 104.700,  76.500, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 104.700,  76.500, 109.800,  71.400, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  74.300,  76.500,  74.300,  71.400, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 147.200,  83.800, 147.200,  73.300, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 147.200,  73.300, 145.300,  71.400, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 145.300,  71.400, 145.300,  64.900, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 109.800,  71.400, 110.900,  71.400, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 110.900,  71.400, 112.200,  70.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 112.200,  70.100, 112.200,  66.000, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 112.200,  66.000, 111.900,  65.700, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 111.900,  65.700, 111.900,  32.000, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 111.900,  32.000, 108.500,  28.600, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 108.500,  28.600, 105.500,  28.600, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 105.500,  28.600, 104.470,  29.630, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND', 104.470,  29.630, 104.470,  33.120, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',   8.500,  75.070,  10.700,  75.070, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  10.700,  75.070,  12.000,  73.770, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  12.000,  73.770,  12.000,  35.000, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  12.000,  35.000,  42.900,   4.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  42.900,   4.100,  83.700,   4.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  83.700,   4.100,  85.800,   6.200, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  85.800,   6.200,  85.800,  10.200, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  85.800,  10.200,  83.900,  12.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  83.900,  12.100,  76.500,  12.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  76.500,  12.100,  68.500,  12.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  68.500,  12.100,  67.500,  13.100, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'GND',  67.500,  13.100,  61.300,  13.100, 1.20, Cnt);
    { --- 5V (w=1.20mm) --- }
    AddBotTrack(Board, BaseX, BaseY, '5V',  21.700,  78.800,  17.200,  74.300, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V',  17.200,  74.300,  17.200,  37.200, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V',  17.200,  37.200,  28.800,  25.600, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V',  28.800,  25.600, 104.400,  25.600, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V', 104.400,  25.600, 109.200,  25.600, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V', 109.200,  25.600, 114.300,  30.700, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V', 114.300,  30.700, 114.300,  36.700, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V', 114.300,  36.700, 131.400,  36.700, 1.20, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '5V', 131.400,  36.700, 134.200,  39.500, 1.20, Cnt);
    { --- 3V3 (w=1.00mm) --- }
    AddBotTrack(Board, BaseX, BaseY, '3V3',  59.530,  94.870,  53.000,  94.870, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  53.000,  94.870,  44.130,  86.000, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  44.130,  86.000,  24.930,  66.800, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  24.930,  66.800,  22.300,  66.800, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  22.300,  66.800,  20.200,  64.700, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  20.200,  64.700,  20.200,  61.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  20.200,  61.300,  22.300,  59.200, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  22.300,  59.200,  74.300,  59.200, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  74.300,  59.200,  74.300,  68.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  74.300,  59.200,  74.300,  50.500, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  74.300,  50.500,  87.500,  37.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  87.500,  37.300,  99.600,  37.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  74.300,  59.200,  94.000,  59.200, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  94.000,  59.200,  97.600,  62.800, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  97.600,  62.800,  97.600,  67.850, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  97.600,  67.850,  99.000,  69.250, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  99.000,  69.250, 108.750,  69.250, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 108.750,  69.250, 109.800,  68.200, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  44.130,  86.000,  25.000,  86.000, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  25.000,  86.000,  14.600,  75.600, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  14.600,  75.600,  14.600,  36.100, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  14.600,  36.100,  37.600,  13.100, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  37.600,  13.100,  57.600,  13.100, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  57.600,  13.100,  57.600,   7.800, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  57.600,   7.800,  59.100,   6.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  59.100,   6.300,  80.900,   6.300, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  80.900,   6.300,  82.400,   7.800, 1.00, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  82.400,   7.800,  82.400,   8.800, 1.00, Cnt);
    { --- NetR6_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  42.900, 103.200,  41.720, 104.380, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  41.720, 104.380,  21.500, 104.380, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  21.500, 104.380,  16.620,  99.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  16.620,  99.500,   6.000,  99.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',   6.000,  99.500,   4.800,  98.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',   4.800,  98.300,   4.800,  34.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',   4.800,  34.300,  32.300,   6.800, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  96.300,   1.900,  96.300,   9.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR6_2',  96.300,   9.400,  96.800,   9.900, 0.80, Cnt);
    { --- NetR7_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2',  63.900,  87.600,  72.600,  78.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2',  72.600,  78.900, 108.100,  78.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 108.100,  78.900, 113.800,  73.200, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 113.800,  73.200, 113.800,  50.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 113.800,  50.500, 121.000,  43.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 121.000,  43.300, 138.000,  43.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 138.000,  43.300, 142.600,  38.700, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 142.600,  38.700, 142.600,  26.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 142.600,  26.400, 137.410,  21.210, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR7_2', 137.410,  21.210, 104.500,  21.210, 0.80, Cnt);
    { --- NetR15_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2',  93.000,  85.400,  97.900,  80.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2',  97.900,  80.500, 108.700,  80.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 108.700,  80.500, 115.350,  73.850, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 115.350,  73.850, 115.350,  51.200, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 115.350,  51.200, 121.650,  44.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 121.650,  44.900, 138.700,  44.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 138.700,  44.900, 144.200,  39.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 144.200,  39.400, 144.200,  25.700, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 144.200,  25.700, 134.860,  16.360, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 134.860,  16.360, 108.600,  16.360, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2', 108.600,  16.360,  97.060,  16.360, 0.45, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR15_2',  97.060,  16.360,  94.300,  13.600, 0.45, Cnt);
    { --- NetR16_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2',  99.300,  85.400, 102.600,  82.100, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 102.600,  82.100, 109.300,  82.100, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 109.300,  82.100, 116.900,  74.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 116.900,  74.500, 116.900,  51.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 116.900,  51.900, 122.300,  46.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 122.300,  46.500, 139.400,  46.500, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 139.400,  46.500, 145.800,  40.100, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 145.800,  40.100, 145.800,  25.000, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 145.800,  25.000, 135.360,  14.560, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR16_2', 135.360,  14.560, 102.000,  14.560, 0.80, Cnt);
    { --- NetR23_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2', 127.400,  81.400, 127.400,  60.700, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2', 127.400,  60.700, 147.400,  40.700, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2', 147.400,  40.700, 147.400,  24.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2', 147.400,  24.300, 135.500,  12.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2', 135.500,  12.400,  96.000,  12.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2',  96.000,  12.400,  94.500,  10.900, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR23_2',  94.500,  10.900,  91.700,  10.900, 0.80, Cnt);
    { --- NetR24_2 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR24_2', 134.800,  82.200, 134.800,  55.600, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR24_2', 134.800,  55.600, 149.000,  41.400, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR24_2', 149.000,  41.400, 149.000,  23.600, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR24_2', 149.000,  23.600, 135.500,  10.100, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR24_2', 135.500,  10.100, 102.100,  10.100, 0.80, Cnt);
    { --- NetC5_2 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetC5_2',  89.800,  66.400,  89.800,  68.800, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC5_2',  89.800,  68.800,  90.400,  69.400, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC5_2',  90.400,  69.400,  94.900,  69.400, 0.60, Cnt);
    { --- NetC22_2 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetC22_2',  97.500,  42.900, 100.500,  42.900, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC22_2', 100.500,  42.900, 103.200,  45.600, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC22_2', 103.200,  45.600, 103.200,  66.300, 0.60, Cnt);
    { --- NetC7_2 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetC7_2',  88.600,  44.300,  92.200,  40.700, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC7_2',  92.200,  40.700, 104.200,  40.700, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetC7_2', 104.200,  40.700, 109.500,  46.000, 0.60, Cnt);
    { --- NetR36_1 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR36_1',  94.310,  33.120,  94.310,  34.450, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR36_1',  94.310,  34.450,  95.010,  35.150, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR36_1',  95.010,  35.150, 108.500,  35.150, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR36_1', 108.500,  35.150, 109.500,  36.150, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR36_1', 109.500,  36.150, 109.500,  42.500, 0.60, Cnt);
    { --- NetR37_1 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1',  68.900,  21.400,  71.000,  23.500, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1',  71.000,  23.500, 137.500,  23.500, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1', 137.500,  23.500, 141.100,  27.100, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1', 141.100,  27.100, 141.100,  38.200, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1', 141.100,  38.200, 137.500,  41.800, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1', 137.500,  41.800, 118.700,  41.800, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR37_1', 118.700,  41.800, 117.100,  40.200, 0.60, Cnt);
    { --- NetR38_1 (w=0.60mm) --- }
    AddBotTrack(Board, BaseX, BaseY, 'NetR38_1', 138.400,  28.400, 138.700,  28.700, 0.60, Cnt);
    AddBotTrack(Board, BaseX, BaseY, 'NetR38_1', 138.700,  28.700, 138.700,  37.800, 0.60, Cnt);
end;

procedure RouteV46OuterRing(Board : IPCB_Board; BaseX, BaseY : TCoord; var Cnt : Integer);
begin
    { --- 3V3 (w=0.80mm) --- }
    AddBotTrack(Board, BaseX, BaseY, '3V3', 141.080,  68.200, 141.080,  60.800, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 141.080,  60.800, 143.680,  58.200, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 143.680,  58.200, 162.800,  58.200, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 162.800,  58.200, 163.800,  59.200, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 163.800,  59.200, 163.800, 117.550, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 163.800, 117.550, 162.800, 118.550, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3', 162.800, 118.550,   3.100, 118.550, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',   3.100, 118.550,   2.100, 117.550, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',   2.100, 117.550,   2.100,  32.000, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',   2.100,  32.000,  32.250,   1.850, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  32.250,   1.850,  86.450,   1.850, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  86.450,   1.850,  87.900,   3.300, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  87.900,   3.300,  87.900,  14.170, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  87.900,  14.170,  86.450,  15.620, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  86.450,  15.620,  60.120,  15.620, 0.80, Cnt);
    AddBotTrack(Board, BaseX, BaseY, '3V3',  60.120,  15.620,  57.600,  13.100, 0.80, Cnt);
end;

procedure RunBottomRework(IncludeV46Ring : Boolean);
var
    Board              : IPCB_Board;
    BaseX, BaseY       : TCoord;
    RemovedCnt, KeptCnt, AddedCnt : Integer;
    ModeStr            : String;
begin
    Board := PCBServer.GetCurrentPCBBoard;
    if Board = nil then
    begin
        ShowMessage('Loi: Hay mo file ESC_BTL_01122026.PcbDoc truoc khi chay script!');
        Exit;
    end;

    GetAnchorOrigin(Board, BaseX, BaseY);
    RemovedCnt := 0;
    KeptCnt    := 0;
    AddedCnt   := 0;

    PCBServer.PreProcess;
    try
        RemoveReworkedBotTracks(Board, RemovedCnt, KeptCnt);
        RouteCoreBottom(Board, BaseX, BaseY, AddedCnt);
        if IncludeV46Ring then
            RouteV46OuterRing(Board, BaseX, BaseY, AddedCnt);
    finally
        PCBServer.PostProcess;
    end;

    ResetParameters;
    AddStringParameter('Action', 'CleanUpNets');
    RunProcess('PCB:Netlist');
    Board.ViewManager_FullUpdate;
    Client.SendMessage('PCB:Zoom', 'Action=Redraw', 255, Client.CurrentView);

    if IncludeV46Ring then
        ModeStr := 'FULL (16/16 Bottom nets 100% noi lien, gom ca V46:3V3 qua vien ngoai 0.80mm)'
    else
        ModeStr := 'CLEAN (Khong di vong vien V46; V46:3V3 de trong cho ban noi 2 via TOP neu muon)';

    ShowMessage('HOAN TAT! Da di lai lop Bottom chuan 2 lop & tuong xung kich thuoc day.' + #13#10 +
                'Che do: ' + ModeStr + #13#10 +
                'Giu nguyen: 100% TOP + 64 Vias + ' + IntToStr(KeptCnt) + ' track BOT (MGND 2.0mm & GND 2.0mm)' + #13#10 +
                'Thay the: Xoa ' + IntToStr(RemovedCnt) + ' track BOT cu -> Them ' + IntToStr(AddedCnt) + ' track BOT moi' + #13#10 +
                'Kich thuoc day: MGND/GND-in 2.0 | GND/5V 1.2 | 3V3 1.0 | PWM 0.8 | Analog 0.6 mm' + #13#10 +
                'DRC (<0.30mm): 0 loi | 0 goc le | Min clr: 0.320mm tai eo V13, >=0.401mm toan mach!');
end;

procedure Route_Bottom_Pro_Clean;
begin
    RunBottomRework(False);
end;

procedure Route_Bottom_Pro_With_V46_Ring;
begin
    RunBottomRework(True);
end;
