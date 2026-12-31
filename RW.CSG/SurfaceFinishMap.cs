using System.Numerics;
using System.Runtime.InteropServices;

namespace RW.CSG;

/// <summary>
/// Immutable, stock-local finish samples shared by the desktop and WebGPU.
/// The little-endian RWF1 format is also the shader storage layout. No mesh,
/// hardware texture handles, or transient component indices are serialized.
/// </summary>
public sealed class SurfaceFinishMap
{
    private const uint Magic = 0x31465752;
    private const int Header = 8;
    private const int BlockWords = 12;
    private const uint HighlightBit = 512;
    private readonly uint[] _words;

    private SurfaceFinishMap(uint[] words) => _words = words;
    public ReadOnlyMemory<uint> Words => _words;
    public Vector3 GridSize => new(_words[1], _words[2], _words[3]);
    public int PaletteCount => (int)_words[4];
    /// <summary>Editable palette index to prior RGBA, exported separately from
    /// RWF1 so existing readers can still render the original appearance.</summary>
    public IReadOnlyDictionary<uint, uint> Undercoats { get; private init; } = new Dictionary<uint, uint>();
    public bool IsEmpty => _words[4] == 1 && _words[6] == 0 && _words.Length == Header + 2;
    public byte[] Encode() => MemoryMarshal.AsBytes(_words.AsSpan()).ToArray();

    /// <summary>Reject malformed counts, directory pointers and palette indices before GPU upload.</summary>
    public static SurfaceFinishMap Decode(ReadOnlySpan<byte> bytes)
    {
        if (bytes.Length < (Header + 2) * 4 || bytes.Length % 4 != 0)
            throw new InvalidDataException("Invalid RWF1 byte length.");
        var words = MemoryMarshal.Cast<byte, uint>(bytes).ToArray();
        if (words[0] != Magic || words[4] == 0 || words[4] > (1 << 22) || words[5] != Header + words[4] ||
            words[Header] != 0 || words[1] is 0 or > 65535 || words[2] is 0 or > 65535 || words[3] is 0 or > 65535)
            throw new InvalidDataException("Invalid RWF1 header.");
        long end = (long)words[5] + (long)Blocks((int)words[1]) * Blocks((int)words[2]) * Blocks((int)words[3]);
        if (end > words.Length) throw new InvalidDataException("Missing RWF1 directory.");
        int blockEnd = (int)end;
        for (int i = (int)words[5]; i < end; i++)
        {
            if (words[i] == 0) continue;
            if (words[i] != blockEnd || blockEnd > words.Length - BlockWords)
                throw new InvalidDataException("Invalid RWF1 block.");
            blockEnd += BlockWords;
        }
        int cursor = blockEnd;
        for (int i = (int)end; i < blockEnd; i += 2)
        {
            if (words[i + 1] != cursor) throw new InvalidDataException("Invalid RWF1 sample offset.");
            cursor += BitOperations.PopCount(words[i]);
            if (cursor > words.Length) throw new InvalidDataException("Missing RWF1 samples.");
        }
        if (cursor != words.Length) throw new InvalidDataException("Invalid RWF1 sample count.");
        for (int i = blockEnd; i < cursor; i++)
            if ((words[i] >> 10) >= words[4]) throw new InvalidDataException("Invalid RWF1 color index.");
        return new SurfaceFinishMap(words);
    }

    private static int Blocks(int n) => (n + 5) / 4;
    private static int Block(int x, int y, int z, int bx, int by) => x / 4 + bx * (y / 4 + by * (z / 4));
    private static int Slot(int x, int y, int z, int axis) => x % 4 + 4 * (y % 4) + 16 * (z % 4) + 64 * axis;

    internal static SurfaceFinishMap Create(int nx, int ny, int nz, ReadOnlySpan<StockSurface.Crossing> samples, HashSet<int> highlights)
    {
        // A 4³ block has 192 possible positive-axis edges. Store six occupancy
        // masks and prefix offsets, followed by just the occupied crossings.
        // Identical colors on different instructions must remain independently
        // selectable. Include their previous finish in the palette key.
        Dictionary<(uint Paint, uint? Undercoat), uint> palette = new() { [(0, null)] = 0 };
        int bx = Blocks(nx), by = Blocks(ny);
        var directory = new int[checked(bx * by * Blocks(nz))];
        foreach (ref readonly var s in samples)
        {
            palette.TryAdd((s.Paint, s.Undercoat), (uint)palette.Count);
            var e = s.Edge;
            directory[Block(e.X, e.Y, e.Z, bx, by)] = 1;
        }
        if (palette.Count == 1 && highlights.Count == 0)
            return new SurfaceFinishMap([Magic, 1, 1, 1, 1, Header + 1, 0, 0, 0, 0]);
        if (palette.Count > 1 << 22) throw new InvalidOperationException("RWF1 palette limit exceeded.");
        int start = Header + palette.Count;
        int blockStart = checked(start + directory.Length);
        int cursor = blockStart;
        for (int i = 0; i < directory.Length; i++)
        {
            if (directory[i] == 0) continue;
            directory[i] = cursor;
            cursor = checked(cursor + BlockWords);
        }
        var words = new uint[checked(cursor + samples.Length)];
        words[0] = Magic;
        words[1] = (uint)nx;
        words[2] = (uint)ny;
        words[3] = (uint)nz;
        words[4] = (uint)palette.Count;
        words[5] = (uint)start;
        var undercoats = new Dictionary<uint, uint>();
        foreach (var (color, id) in palette)
        {
            words[Header + id] = color.Paint;
            if (color.Undercoat is uint prior) undercoats[id] = prior;
        }
        for (int i = 0; i < directory.Length; i++) words[start + i] = (uint)directory[i];

        foreach (ref readonly var s in samples)
        {
            var e = s.Edge;
            int slot = Slot(e.X, e.Y, e.Z, e.Axis);
            int pair = directory[Block(e.X, e.Y, e.Z, bx, by)] + 2 * (slot / 32);
            words[pair] |= 1u << (slot % 32);
        }
        int offset = cursor;
        for (int i = blockStart; i < cursor; i += 2)
        {
            words[i + 1] = (uint)offset;
            offset += BitOperations.PopCount(words[i]);
        }
        foreach (ref readonly var s in samples)
        {
            var e = s.Edge;
            int slot = Slot(e.X, e.Y, e.Z, e.Axis);
            int pair = directory[Block(e.X, e.Y, e.Z, bx, by)] + 2 * (slot / 32);
            uint bit = 1u << (slot % 32);
            int index = (int)words[pair + 1] + BitOperations.PopCount(words[pair] & (bit - 1));
            words[index] = (palette[(s.Paint, s.Undercoat)] << 10) | (highlights.Contains(s.Face) ? HighlightBit : 0) |
                (s.Positive ? 256u : 0) | (uint)MathF.Round(s.Fraction * 255);
        }
        return new SurfaceFinishMap(words) { Undercoats = undercoats };
    }

    /// <summary>Sample RGB and tint strength in [0,1]. Bare wood has zero strength.</summary>
    public Vector4 Sample(Vector3 point, Vector3 normal, Vector3 stockSize)
    {
        uint packed = _words[Header + (Find(point, normal, stockSize) >> 10)];
        return new Vector4(packed & 255, (packed >> 8) & 255, (packed >> 16) & 255, packed >> 24) / 255;
    }

    public bool IsHighlighted(Vector3 point, Vector3 normal, Vector3 stockSize) =>
        (Find(point, normal, stockSize) & HighlightBit) != 0;

    private uint Find(Vector3 point, Vector3 normal, Vector3 size)
    {
        if (IsEmpty) return 0;
        Vector3 p = Vector3.Clamp(point / size, Vector3.Zero, Vector3.One) * GridSize + new Vector3(.5f);
        int bx = Blocks((int)_words[1]), by = Blocks((int)_words[2]);
        float best = float.PositiveInfinity;
        uint result = 0;
        for (int axis = 0; axis < 3; axis++)
        for (int i = 0; i < 4; i++)
        {
            int x = (int)p.X + (axis == 0 ? 0 : i & 1);
            int y = (int)p.Y + (axis == 1 ? 0 : axis == 0 ? i & 1 : i >> 1);
            int z = (int)p.Z + (axis == 2 ? 0 : i >> 1);
            int ptr = (int)_words[(int)_words[5] + Block(x, y, z, bx, by)];
            if (ptr == 0) continue;
            int slot = Slot(x, y, z, axis);
            int pair = ptr + 2 * (slot / 32);
            uint mask = _words[pair], bit = 1u << (slot % 32);
            if ((mask & bit) == 0) continue;
            uint sample = _words[(int)_words[pair + 1] + BitOperations.PopCount(mask & (bit - 1))];
            if (((sample & 256) == 0 ? -1 : 1) * normal[axis] < 0) continue;
            Vector3 delta = new Vector3(x, y, z) - p;
            delta[axis] += (sample & 255) / 255f;
            float distance = delta.LengthSquared();
            if (distance >= best) continue;
            best = distance;
            result = sample;
        }
        return result;
    }
}
