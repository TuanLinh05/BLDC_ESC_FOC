using System.Collections.ObjectModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;

namespace EscDemoStudio.ViewModels;

public sealed partial class UtilitiesViewModel : ObservableObject
{
    private readonly IEscTransport _transport;
    private readonly Action<string, StatusTone> _setFeedback;
    private readonly Action _refreshAllAfterNvm;
    private readonly Func<bool> _isIdleAndConnected;
    private bool _chimeActive;
    private bool _sawChimeState;

    public UtilitiesViewModel(
        IEscTransport transport,
        Action<string, StatusTone> setFeedback,
        Action refreshAllAfterNvm,
        Func<bool> isIdleAndConnected)
    {
        _transport = transport;
        _setFeedback = setFeedback;
        _refreshAllAfterNvm = refreshAllAfterNvm;
        _isIdleAndConnected = isIdleAndConnected;

        ChimeSongs = new ObservableCollection<OptimizedPresets.ChimeSongChoice>(OptimizedPresets.ChimeSongs);
        _selectedChimeSong = ChimeSongs[1]; // Mario Intro default

        BootSongChoices = new ObservableCollection<OptimizedPresets.ChimeSongChoice>(OptimizedPresets.BootSongChoices);
        _selectedBootSong = BootSongChoices[2]; // Mario Intro default

        TelemetryRows =
        [
            new("Tốc độ (Thực / Đặt)", "--", "Điện trở pha (Rs)", "105 mOhm (Mặc định)"),
            new("Vị trí cơ học (Thực / Sai số)", "--", "Điện cảm pha (Ls)", "25 uH (Mặc định)"),
            new("Nguồn Bus (V_bus / P_in)", "--", "Từ thông nam châm (psi_f)", "895 uWb (Mặc định)"),
            new("Dòng tổng & 3 pha (Iu/Iv/Iw)", "--", "Offset 0A (INA240)", "Chưa hiệu chuẩn"),
            new("Điều khiển (Id/Iq & Vd/Vq)", "--", "MT6701 & Home 0 deg", "Chưa kiểm tra"),
            new("Hiệu năng ISR 16 kHz", "--", "Anti-Cogging & Bảo vệ", "Chưa học LUT - 0 lỗi"),
        ];
    }

    public ObservableCollection<TelemetryRowItem> TelemetryRows { get; }
    public ObservableCollection<OptimizedPresets.ChimeSongChoice> ChimeSongs { get; }
    public ObservableCollection<OptimizedPresets.ChimeSongChoice> BootSongChoices { get; }

    [ObservableProperty] private OptimizedPresets.ChimeSongChoice _selectedChimeSong;
    [ObservableProperty] private OptimizedPresets.ChimeSongChoice _selectedBootSong;
    [ObservableProperty] private string _chimeStatusText = "Sẵn sàng phát nhạc 3 bè qua cuộn dây động cơ";
    [ObservableProperty] private string _nvmStatusText = "Flash Sector 5: Chưa thao tác";
    [ObservableProperty] private StatusTone _nvmStatusTone = StatusTone.Neutral;
    [ObservableProperty] private string _perfBenchText = "ISR: -- us";

    [RelayCommand]
    public void PlayChime()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Dừng động cơ về IDLE trước khi phát nhạc Chime", StatusTone.Warning);
            return;
        }
        int sid = SelectedChimeSong.SongId;
        _chimeActive = true;
        _sawChimeState = false;
        ChimeStatusText = $"Đang phát: {SelectedChimeSong.Label}";
        _setFeedback($"Đang phát nhạc Chime 3 bè: {SelectedChimeSong.Label}", StatusTone.Info);
        _transport.SendCommand(EscProtocol.BuildFocChime(sid));
    }

    [RelayCommand]
    public void SaveBootSong()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Dừng động cơ về IDLE trước khi lưu Boot Song vào Flash", StatusTone.Warning);
            return;
        }
        int sid = SelectedBootSong.SongId;
        NvmStatusText = "Đang lưu Boot Song...";
        NvmStatusTone = StatusTone.Warning;
        _setFeedback($"Đang đặt Boot Song ({SelectedBootSong.Label}) & lưu vào Flash...", StatusTone.Info);
        _transport.SendCommand(EscProtocol.BuildFocBootSong(sid));
        _transport.SendCommand(EscProtocol.BuildFocSave());
    }

    [RelayCommand]
    public void SaveFlash()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Cần dừng động cơ về IDLE trước khi lưu Flash Sector 5", StatusTone.Warning);
            return;
        }
        NvmStatusText = "Đang ghi Flash...";
        NvmStatusTone = StatusTone.Warning;
        _transport.SendCommand(EscProtocol.BuildFocSave());
    }

    [RelayCommand]
    public void LoadFlash()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Cần dừng động cơ về IDLE trước khi tải Flash", StatusTone.Warning);
            return;
        }
        NvmStatusText = "Đang đọc Flash...";
        NvmStatusTone = StatusTone.Warning;
        _transport.SendCommand(EscProtocol.BuildFocLoad());
    }

    [RelayCommand]
    public void ResetNvm()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Cần dừng động cơ về IDLE trước khi Reset Flash NVM", StatusTone.Warning);
            return;
        }
        NvmStatusText = "Đang xóa Sector 5...";
        NvmStatusTone = StatusTone.Warning;
        _transport.SendCommand(EscProtocol.BuildFocNvmReset());
    }

    [RelayCommand]
    public void RunPerfBench()
    {
        if (!_isIdleAndConnected())
        {
            _setFeedback("Chế độ đo ISR Benchmark (0V) yêu cầu động cơ đang IDLE", StatusTone.Warning);
            return;
        }
        _setFeedback("Đang chạy 0V ISR Benchmark (Hybrid + Ref-DT + H6-PR + Scope)...", StatusTone.Info);
        _transport.SendCommand(EscProtocol.BuildFocPerf(2));
    }

    public void SyncBootSongFromHomeInfo(int bootSongId)
    {
        OptimizedPresets.ChimeSongChoice? match = BootSongChoices.FirstOrDefault(c => c.SongId == bootSongId);
        if (match is not null)
        {
            SelectedBootSong = match;
        }
    }

    public void OnFocFrame(FocFrame foc)
    {
        if (!_chimeActive)
        {
            return;
        }
        if (foc.State == FocState.Chime)
        {
            _sawChimeState = true;
        }
        else if (_sawChimeState && foc.State == FocState.Idle)
        {
            _chimeActive = false;
            _sawChimeState = false;
            ChimeStatusText = "Hoàn tất phát nhạc - Sẵn sàng";
        }
    }

    public void OnResponse(ProtocolResponse resp)
    {
        if (resp.Ok && resp.Tag == "FOC_SAVE")
        {
            string slotInfo = resp.Extra.Count >= 2 ? $"Seq #{resp.Extra[0]} - Slot {resp.Extra[1]}" : "OK";
            NvmStatusText = $"Đã lưu Flash ({slotInfo})";
            NvmStatusTone = StatusTone.Success;
            _setFeedback($"Đã lưu toàn bộ hiệu chuẩn, MT6701, Home & Boot Song vào Flash ({slotInfo})", StatusTone.Success);
        }
        else if (resp.Ok && resp.Tag == "FOC_LOAD")
        {
            string slotInfo = resp.Extra.Count >= 2 ? $"Seq #{resp.Extra[0]} - Slot {resp.Extra[1]}" : "OK";
            NvmStatusText = $"Đã tải Flash ({slotInfo})";
            NvmStatusTone = StatusTone.Success;
            _setFeedback($"Đã nạp lại cấu hình từ Flash ({slotInfo})", StatusTone.Success);
            _refreshAllAfterNvm();
        }
        else if (resp.Ok && resp.Tag == "FOC_NVM_RESET")
        {
            NvmStatusText = "Đã khôi phục mặc định (Flash sạch)";
            NvmStatusTone = StatusTone.Warning;
            _setFeedback("Đã xóa Flash Sector 5 và trả về mặc định v3.9", StatusTone.Warning);
            _refreshAllAfterNvm();
        }
        else if (!resp.Ok && (resp.Tag.StartsWith("NVM_", StringComparison.Ordinal) || resp.Tag == "NO_NVM"))
        {
            NvmStatusText = $"Flash: {resp.Tag}";
            NvmStatusTone = StatusTone.Warning;
            _setFeedback($"Thao tác Flash không thành công: {resp.Tag}", StatusTone.Warning);
        }
        else if (EscProtocol.TryParsePerf(resp, out PerfSnapshot perf))
        {
            PerfBenchText = string.Create(CultureInfo.InvariantCulture, $"ISR: {perf.LastUs:0.0} us (Max {perf.MaxUs:0.0} us, OVR {perf.Overruns})");
            TelemetryRows[5].MeasuredValue = PerfBenchText;
        }
        else if (resp.Ok && resp.Tag == "FOC_CHIME")
        {
            int sid = resp.Extra.Count > 0 && int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int id) ? id : -1;
            string label = ChimeSongs.FirstOrDefault(s => s.SongId == sid)?.Label ?? $"Bài #{sid}";
            _chimeActive = true;
            ChimeStatusText = $"Đang phát: {label}";
        }
        else if (!resp.Ok && resp.Tag == "FOC_CHIME_REJECT")
        {
            _chimeActive = false;
            _sawChimeState = false;
            ChimeStatusText = "Không thể phát nhạc (cần trạng thái IDLE)";
        }
    }

    public void ResetOnDisconnect()
    {
        _chimeActive = false;
        _sawChimeState = false;
        NvmStatusText = "Flash Sector 5: Chưa kết nối";
        NvmStatusTone = StatusTone.Neutral;
        PerfBenchText = "ISR: -- us";
        ChimeStatusText = "Sẵn sàng phát nhạc 3 bè qua cuộn dây động cơ";
    }
}
