using System.Text.Json;
using System.Text.Json.Serialization;
using OpenPnP.Core.Models;

namespace OpenPnP.Persistence;

public interface IConfigurationStore
{
    string ConfigFilePath { get; }
    Task<MachineConfiguration> LoadOrCreateDefaultAsync(CancellationToken ct = default);
    Task SaveAsync(MachineConfiguration configuration, CancellationToken ct = default);
}

/// <summary>
/// 基于 System.Text.Json 的机台配置持久化存储。
/// </summary>
public sealed class JsonConfigurationStore : IConfigurationStore
{
    private static readonly JsonSerializerOptions SerializerOptions = new()
    {
        WriteIndented = true,
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        Converters = { new JsonStringEnumConverter() }
    };

    public string ConfigFilePath { get; }

    public JsonConfigurationStore(string? configDirectory = null)
    {
        var dir = string.IsNullOrWhiteSpace(configDirectory)
            ? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), ".openpnp-net")
            : configDirectory;

        ConfigFilePath = Path.Combine(dir, "machine.json");
    }

    public async Task<MachineConfiguration> LoadOrCreateDefaultAsync(CancellationToken ct = default)
    {
        if (!File.Exists(ConfigFilePath))
        {
            var defaults = MachineConfiguration.CreateDefault();
            await SaveAsync(defaults, ct).ConfigureAwait(false);
            return defaults;
        }

        await using var stream = File.OpenRead(ConfigFilePath);
        var loaded = await JsonSerializer.DeserializeAsync<MachineConfiguration>(stream, SerializerOptions, ct)
            .ConfigureAwait(false);

        return loaded ?? MachineConfiguration.CreateDefault();
    }

    public async Task SaveAsync(MachineConfiguration configuration, CancellationToken ct = default)
    {
        var dir = Path.GetDirectoryName(ConfigFilePath);
        if (!string.IsNullOrEmpty(dir))
        {
            Directory.CreateDirectory(dir);
        }

        // 原子写入：先写临时文件再替换，避免断电损坏配置
        var tempPath = ConfigFilePath + ".tmp";
        await using (var stream = File.Create(tempPath))
        {
            await JsonSerializer.SerializeAsync(stream, configuration, SerializerOptions, ct)
                .ConfigureAwait(false);
        }

        File.Move(tempPath, ConfigFilePath, overwrite: true);
    }
}
