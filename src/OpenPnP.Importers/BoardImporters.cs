using System.Globalization;
using System.Text.RegularExpressions;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;

namespace OpenPnP.Importers;

public sealed record BoardImportResult(
    string SourceFormat,
    IReadOnlyList<Placement> Placements,
    IReadOnlyList<Part> DiscoveredParts,
    IReadOnlyList<Package> DiscoveredPackages,
    IReadOnlyList<string> Warnings);

public interface IBoardImporter
{
    string FormatName { get; }
    bool CanImport(string filePath, string? headerSample = null);
    BoardImportResult ImportFromFile(string filePath, Location? boardOriginOffset = null);
    BoardImportResult ImportFromText(string content, Location? boardOriginOffset = null);
}

internal static class ImportParsingHelpers
{
    private static readonly Regex NumberUnitRegex = new(
        @"^\s*([+-]?\d+(?:\.\d+)?)\s*(mm|mil|mils|in|inch|inches|cm|um)?\s*$",
        RegexOptions.IgnoreCase | RegexOptions.Compiled);

    public static double ParseLengthMm(string raw, LengthUnit defaultUnit = LengthUnit.Millimeters)
    {
        var match = NumberUnitRegex.Match(raw.Trim().Trim('"'));
        if (!match.Success)
        {
            throw new FormatException($"Cannot parse length '{raw}'.");
        }

        double value = double.Parse(match.Groups[1].Value, CultureInfo.InvariantCulture);
        string unitStr = match.Groups[2].Value.ToLowerInvariant();
        LengthUnit unit = unitStr switch
        {
            "mm" => LengthUnit.Millimeters,
            "cm" => LengthUnit.Centimeters,
            "mil" or "mils" => LengthUnit.Mils,
            "in" or "inch" or "inches" => LengthUnit.Inches,
            "um" => LengthUnit.Microns,
            _ => defaultUnit
        };

        return new Length(value, unit).ToMillimeters();
    }

    public static BoardSide ParseSide(string raw)
    {
        string s = raw.Trim().Trim('"').ToLowerInvariant();
        if (s is "b" or "bot" or "bottom" or "b.cu" or "back")
        {
            return BoardSide.Bottom;
        }
        return BoardSide.Top;
    }

    public static List<string> SplitCsvLine(string line)
    {
        var result = new List<string>();
        bool inQuotes = false;
        var current = new System.Text.StringBuilder();

        for (int i = 0; i < line.Length; i++)
        {
            char ch = line[i];
            if (ch == '"')
            {
                if (inQuotes && i + 1 < line.Length && line[i + 1] == '"')
                {
                    current.Append('"');
                    i++;
                }
                else
                {
                    inQuotes = !inQuotes;
                }
            }
            else if (ch == ',' && !inQuotes)
            {
                result.Add(current.ToString().Trim());
                current.Clear();
            }
            else
            {
                current.Append(ch);
            }
        }
        result.Add(current.ToString().Trim());
        return result;
    }
}

/// <summary>
/// KiCad Pcbnew .pos 坐标文件解析器（兼容毫米/英寸单位及 F.Cu / B.Cu 面板识别）。
/// </summary>
public sealed class KiCadPosImporter : IBoardImporter
{
    public string FormatName => "KiCad (.pos)";

    public bool CanImport(string filePath, string? headerSample = null) =>
        filePath.EndsWith(".pos", StringComparison.OrdinalIgnoreCase)
        || (headerSample?.Contains("Module positions", StringComparison.OrdinalIgnoreCase) ?? false);

    public BoardImportResult ImportFromFile(string filePath, Location? boardOriginOffset = null) =>
        ImportFromText(File.ReadAllText(filePath), boardOriginOffset);

    public BoardImportResult ImportFromText(string content, Location? boardOriginOffset = null)
    {
        var offset = boardOriginOffset ?? Location.Zero;
        var placements = new List<Placement>();
        var parts = new Dictionary<string, Part>(StringComparer.OrdinalIgnoreCase);
        var packages = new Dictionary<string, Package>(StringComparer.OrdinalIgnoreCase);
        var warnings = new List<string>();

        var unit = LengthUnit.Millimeters;
        int lineNo = 0;

        foreach (var rawLine in content.Split(["\r\n", "\n"], StringSplitOptions.None))
        {
            lineNo++;
            var line = rawLine.Trim();
            if (string.IsNullOrEmpty(line)) continue;

            if (line.StartsWith('#'))
            {
                if (line.Contains("Unit = inches", StringComparison.OrdinalIgnoreCase))
                {
                    unit = LengthUnit.Inches;
                }
                else if (line.Contains("Unit = mm", StringComparison.OrdinalIgnoreCase))
                {
                    unit = LengthUnit.Millimeters;
                }
                continue;
            }

            // 标准 KiCad .pos 7列：Ref Val Package PosX PosY Rot Side
            var tokens = Regex.Split(line, @"\s+");
            if (tokens.Length < 7)
            {
                warnings.Add($"Line {lineNo}: expected >=7 columns, skipped.");
                continue;
            }

            try
            {
                string refDes = tokens[0];
                string val = tokens[1];
                string pkgId = tokens[2];
                double xMm = ImportParsingHelpers.ParseLengthMm(tokens[3], unit) + offset.X;
                double yMm = ImportParsingHelpers.ParseLengthMm(tokens[4], unit) + offset.Y;
                double rot = Location.NormalizeAngle(double.Parse(tokens[5], CultureInfo.InvariantCulture));
                var side = ImportParsingHelpers.ParseSide(tokens[6]);

                string partId = $"{pkgId}-{val}";
                packages.TryAdd(pkgId, new Package { Id = pkgId, Description = pkgId });
                parts.TryAdd(partId, new Part { Id = partId, Name = val, PackageId = pkgId });

                bool isFiducial = refDes.StartsWith("FID", StringComparison.OrdinalIgnoreCase);
                placements.Add(new Placement
                {
                    Id = refDes,
                    PartId = partId,
                    Side = side,
                    Type = isFiducial ? PlacementType.Fiducial : PlacementType.Placement,
                    Location = new Location(xMm, yMm, isFiducial ? 0 : -12, rot, LengthUnit.Millimeters),
                    Enabled = true,
                    Status = "Pending"
                });
            }
            catch (Exception ex)
            {
                warnings.Add($"Line {lineNo}: {ex.Message}");
            }
        }

        return new BoardImportResult(FormatName, placements, parts.Values.ToList(), packages.Values.ToList(), warnings);
    }
}

/// <summary>
/// Altium Designer Pick-and-Place CSV 及通用 SMT CSV 坐标文件解析器。
/// </summary>
public sealed class AltiumAndCsvBoardImporter : IBoardImporter
{
    public string FormatName => "Altium / Generic CSV";

    public bool CanImport(string filePath, string? headerSample = null) =>
        filePath.EndsWith(".csv", StringComparison.OrdinalIgnoreCase)
        || (headerSample?.Contains("Designator", StringComparison.OrdinalIgnoreCase) ?? false);

    public BoardImportResult ImportFromFile(string filePath, Location? boardOriginOffset = null) =>
        ImportFromText(File.ReadAllText(filePath), boardOriginOffset);

    public BoardImportResult ImportFromText(string content, Location? boardOriginOffset = null)
    {
        var offset = boardOriginOffset ?? Location.Zero;
        var placements = new List<Placement>();
        var parts = new Dictionary<string, Part>(StringComparer.OrdinalIgnoreCase);
        var packages = new Dictionary<string, Package>(StringComparer.OrdinalIgnoreCase);
        var warnings = new List<string>();

        var lines = content.Split(["\r\n", "\n"], StringSplitOptions.RemoveEmptyEntries);
        if (lines.Length == 0)
        {
            return new BoardImportResult(FormatName, placements, [], [], ["Empty CSV file."]);
        }

        // 查找表头行（跳过 Altium 顶部可能的元信息说明行）
        int headerIdx = -1;
        List<string> headers = [];
        for (int i = 0; i < Math.Min(15, lines.Length); i++)
        {
            var cols = ImportParsingHelpers.SplitCsvLine(lines[i]);
            if (FindColumn(cols, "Designator", "Ref", "RefDes", "Id", "Part") >= 0 &&
                FindColumn(cols, "Mid X", "PosX", "Center-X(mm)", "X") >= 0)
            {
                headerIdx = i;
                headers = cols;
                break;
            }
        }

        if (headerIdx < 0)
        {
            warnings.Add("Could not find recognized CSV header row (Designator/Ref + Mid X/PosX/X).");
            return new BoardImportResult(FormatName, placements, [], [], warnings);
        }

        int colId = FindColumn(headers, "Designator", "Ref", "RefDes", "Id");
        int colFootprint = FindColumn(headers, "Footprint", "Package");
        int colComment = FindColumn(headers, "Comment", "Val", "Value", "Part", "PartId");
        int colX = FindColumn(headers, "Mid X", "PosX", "Center-X(mm)", "X");
        int colY = FindColumn(headers, "Mid Y", "PosY", "Center-Y(mm)", "Y");
        int colRot = FindColumn(headers, "Rotation", "Rot", "Angle");
        int colLayer = FindColumn(headers, "Layer", "Side", "TB");

        for (int i = headerIdx + 1; i < lines.Length; i++)
        {
            var cols = ImportParsingHelpers.SplitCsvLine(lines[i]);
            if (cols.Count <= Math.Max(colX, colY))
            {
                continue;
            }

            try
            {
                string id = cols[colId];
                if (string.IsNullOrWhiteSpace(id)) continue;

                string pkgId = colFootprint >= 0 && colFootprint < cols.Count ? cols[colFootprint] : "UNKNOWN";
                string comment = colComment >= 0 && colComment < cols.Count ? cols[colComment] : pkgId;
                double xMm = ImportParsingHelpers.ParseLengthMm(cols[colX]) + offset.X;
                double yMm = ImportParsingHelpers.ParseLengthMm(cols[colY]) + offset.Y;
                double rot = colRot >= 0 && colRot < cols.Count && double.TryParse(cols[colRot], NumberStyles.Float, CultureInfo.InvariantCulture, out var r)
                    ? Location.NormalizeAngle(r)
                    : 0;
                var side = colLayer >= 0 && colLayer < cols.Count
                    ? ImportParsingHelpers.ParseSide(cols[colLayer])
                    : BoardSide.Top;

                string partId = string.IsNullOrWhiteSpace(comment) ? pkgId : $"{pkgId}-{comment}";
                packages.TryAdd(pkgId, new Package { Id = pkgId, Description = pkgId });
                parts.TryAdd(partId, new Part { Id = partId, Name = comment, PackageId = pkgId });

                bool isFiducial = id.StartsWith("FID", StringComparison.OrdinalIgnoreCase);
                placements.Add(new Placement
                {
                    Id = id,
                    PartId = partId,
                    Side = side,
                    Type = isFiducial ? PlacementType.Fiducial : PlacementType.Placement,
                    Location = new Location(xMm, yMm, isFiducial ? 0 : -12, rot, LengthUnit.Millimeters),
                    Enabled = true,
                    Status = "Pending"
                });
            }
            catch (Exception ex)
            {
                warnings.Add($"Row {i + 1}: {ex.Message}");
            }
        }

        return new BoardImportResult(FormatName, placements, parts.Values.ToList(), packages.Values.ToList(), warnings);
    }

    private static int FindColumn(IReadOnlyList<string> headers, params string[] aliases)
    {
        for (int i = 0; i < headers.Count; i++)
        {
            foreach (var alias in aliases)
            {
                if (headers[i].Equals(alias, StringComparison.OrdinalIgnoreCase))
                {
                    return i;
                }
            }
        }
        return -1;
    }
}

public sealed class BoardImportService
{
    private readonly IReadOnlyList<IBoardImporter> _importers =
    [
        new KiCadPosImporter(),
        new AltiumAndCsvBoardImporter()
    ];

    public BoardImportResult ImportFile(string filePath, Location? boardOriginOffset = null)
    {
        string text = File.ReadAllText(filePath);
        string sample = text.Length > 400 ? text[..400] : text;

        var importer = _importers.FirstOrDefault(i => i.CanImport(filePath, sample))
            ?? throw new NotSupportedException($"Unsupported board coordinate format: {Path.GetFileName(filePath)}");

        return importer.ImportFromFile(filePath, boardOriginOffset);
    }
}
