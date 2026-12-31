using System.Numerics;
using System.Runtime.InteropServices;

namespace RW.CSG;

/// <summary>Oriented point on a part in stock coordinates (mm, Z up).</summary>
public readonly record struct SurfaceAnchor(Vector3 Point, Vector3 Normal);

[Flags]
public enum SurfaceScope
{
    Manual = 0,
    Top = 1,
    Bottom = 2,
    Sides = 4,
    All = Top | Bottom | Sides
}

/// <summary>Color and strength use [0,1]. Strength 1 represents opaque paint.</summary>
public sealed record SurfaceCoat(
    Vector3 Color, float Strength, SurfaceScope Scope, bool ExposedOnly = false,
    IReadOnlyList<SurfaceAnchor>? Includes = null, IReadOnlyList<SurfaceAnchor>? Excludes = null);

/// <summary>
/// A snapshot of the exposed surface at one point in a subtractive machining schedule.
/// Each crossing of a grid edge belongs to one connected face. Its coating survives
/// precisely while that crossing remains fixed. No history lives in the volume, so
/// stamping, seeking and removal statistics are independent of surface editing.
/// </summary>
public sealed partial class StockSurface
{
    internal readonly record struct Edge(int X, int Y, int Z, int Axis)
    {
        public Edge Shift(int axis, int count) => axis switch
        {
            0 => this with { X = X + count },
            1 => this with { Y = Y + count },
            _ => this with { Z = Z + count }
        };

        public Vector3 Start => new(X, Y, Z);
        public int Along => Axis switch { 0 => X, 1 => Y, _ => Z };
    }

    internal struct Crossing(Edge edge, float fraction, Vector3 normal, int face, uint paint)
    {
        public readonly Edge Edge = edge;
        public readonly float Fraction = fraction;
        public readonly Vector3 Normal = normal;
        public int Face = face;
        public uint Paint = paint;
        // Null means this sample is outside the replaceable coating. Zero
        // represents a targeted sample whose previous surface was uncoated.
        public uint? Undercoat;
        public readonly bool Positive => Normal[Edge.Axis] > 0;
        public readonly Vector3 GridPoint => Edge.Start + AxisVector(Edge.Axis) * Fraction;
    }

    private readonly Dictionary<Edge, int> _index = new();
    private readonly List<Crossing> _crossings = [];
    private readonly List<SurfaceAnchor> _unresolved = [];
    private SparseSdfVolume? _pickVolume;
    private readonly Vector3 _spacing;
    private readonly Vector3 _size;
    private readonly int _nx, _ny, _nz;
    private static readonly Vector3 HalfCell = new(.5f);

    /// <summary>Nominal pitch in mm. Actual spacing fits the exact stock dimensions.</summary>
    public float Pitch { get; }
    public Vector3 GridSize => new(_nx, _ny, _nz);
    public Vector3 VisibleSize => _size;
    public int CrossingCount => _crossings.Count;
    public int FaceCount { get; private set; }
    public IReadOnlyList<SurfaceAnchor> Unresolved => _unresolved;

    /// <summary>Fork the editable finish state and share the immutable lookup index.</summary>
    public StockSurface Copy() => new(this);

    private StockSurface(StockSurface source) : this(source._size, source.Pitch)
    {
        _index = source._index;
        _crossings = new List<Crossing>(source._crossings);
        _pickVolume = source._pickVolume;
        FaceCount = source.FaceCount;
    }

    private StockSurface(Vector3 size, float pitch)
    {
        _size = size;
        Pitch = pitch;
        _nx = Cells(size.X);
        _ny = Cells(size.Y);
        _nz = Cells(size.Z);
        _spacing = size / GridSize;
        int Cells(float length) => Math.Max(1, checked((int)MathF.Ceiling(length / pitch)));
    }

    /// <summary>
    /// Capture after the cutter has stopped. Pass the preceding snapshot for the same
    /// physical part to transfer its remaining finishes. Subsequent stamps are safe.
    /// </summary>
    public static StockSurface Capture(SparseSdfVolume volume, Vector3 visibleSize,
        StockSurface? previous = null, CancellationToken cancellationToken = default, float? pitch = null)
    {
        ArgumentNullException.ThrowIfNull(volume);
        cancellationToken.ThrowIfCancellationRequested();
        if (!Finite(visibleSize) || Vector3.Min(visibleSize, Vector3.Zero) != Vector3.Zero ||
            visibleSize.X == 0 || visibleSize.Y == 0 || visibleSize.Z == 0)
            throw new ArgumentOutOfRangeException(nameof(visibleSize));
        if (previous != null && previous._size != visibleSize)
            throw new ArgumentException("Surface history must refer to the same stock dimensions.", nameof(previous));

        // Surface memory scales with area. Bound both the nominal exterior sample
        // count and the block index for thick stock, independent of the SDF budget.
        float exterior = 2 * (visibleSize.X * visibleSize.Y + visibleSize.Y * visibleSize.Z + visibleSize.X * visibleSize.Z);
        float nominal = pitch ?? previous?.Pitch ?? MathF.Max(volume.VoxelSize, MathF.Max(
            MathF.Sqrt(exterior / 1_500_000f), MathF.Cbrt(visibleSize.X * visibleSize.Y * visibleSize.Z / 128_000_000f)));
        if (!(nominal > 0) || !float.IsFinite(nominal) || previous != null && previous.Pitch != nominal)
            throw new ArgumentOutOfRangeException(nameof(pitch));

        var result = new StockSurface(visibleSize, nominal) { _pickVolume = volume };
        result.Scan(volume, previous, cancellationToken);
        result.Segment(volume, cancellationToken);
        return result;
    }

    /// <summary>
    /// Apply one coating in place. An ambiguous selection fails atomically, with its
    /// anchors reported in Unresolved. Includes extend the preset and exclusions win.
    /// </summary>
    public bool Apply(SurfaceCoat coat, bool replaceable = false) =>
        Apply(coat, out _, replaceable);

    /// <summary>
    /// Measure the surface selected at application time, including material that
    /// may later be covered or cut away. Resolution follows the stock sampling grid.
    /// </summary>
    public bool Apply(SurfaceCoat coat, out double areaMm2, bool replaceable = false)
    {
        areaMm2 = 0;
        ArgumentNullException.ThrowIfNull(coat);
        if (!Finite(coat.Color) || !float.IsFinite(coat.Strength))
            throw new ArgumentOutOfRangeException(nameof(coat));
        _unresolved.Clear();
        HashSet<int> include = Resolve(coat.Includes);
        HashSet<int> exclude = Resolve(coat.Excludes);
        if (_unresolved.Count > 0) return false;

        // A patch dA projects |n_i| dA onto the grid perpendicular to axis i.
        // Weight each crossing by |n_i| again so the three grids contribute
        // (nx² + ny² + nz²) dA = dA, including inclined cuts and vertical walls.
        Span<double> weighted = stackalloc double[3];
        weighted.Clear();
        uint paint = EncodeColor(coat.Color, coat.Strength);
        foreach (ref Crossing sample in CollectionsMarshal.AsSpan(_crossings))
        {
            if (coat.ExposedOnly && sample.Paint != 0 || exclude.Contains(sample.Face)) continue;
            if (include.Contains(sample.Face) || (coat.Scope & Classify(sample.Normal)) != 0)
            {
                int axis = sample.Edge.Axis;
                weighted[axis] += Math.Abs(sample.Normal[axis]);
                sample.Undercoat = replaceable ? sample.Paint : null;
                sample.Paint = paint;
            }
        }
        double dx = (double)_size.X / _nx, dy = (double)_size.Y / _ny, dz = (double)_size.Z / _nz;
        areaMm2 = weighted[0] * dy * dz + weighted[1] * dx * dz + weighted[2] * dx * dy;
        return true;
    }

    private HashSet<int> Resolve(IReadOnlyList<SurfaceAnchor>? anchors)
    {
        HashSet<int> faces = [];
        if (anchors != null)
            foreach (SurfaceAnchor anchor in anchors)
                if (TryResolve(anchor, out int id)) faces.Add(id);
                else _unresolved.Add(anchor);
        return faces;
    }

    private static SurfaceScope Classify(Vector3 normal) =>
        normal.Z > CreaseCosine ? SurfaceScope.Top :
        normal.Z < -CreaseCosine ? SurfaceScope.Bottom : SurfaceScope.Sides;

    private static uint EncodeColor(Vector3 rgb, float strength)
    {
        static uint Pack(float x) => (uint)MathF.Round(Math.Clamp(x, 0, 1) * 255f);
        uint alpha = Pack(strength);
        return alpha == 0 ? 0 : Pack(rgb.X) | (Pack(rgb.Y) << 8) | (Pack(rgb.Z) << 16) | (alpha << 24);
    }

    public SurfaceFinishMap ToFinishMap(IReadOnlyList<SurfaceAnchor>? highlights = null)
    {
        HashSet<int> faces = [];
        if (highlights != null)
            foreach (SurfaceAnchor anchor in highlights)
                if (TryResolve(anchor, out int face)) faces.Add(face);
        return SurfaceFinishMap.Create(_nx, _ny, _nz, CollectionsMarshal.AsSpan(_crossings), faces);
    }

    /// <summary>
    /// Resolve finishes after further subtraction without rebuilding connectivity.
    /// A moved crossing cannot inherit a coating, even when the same grid edge
    /// still intersects the recut stock.
    /// </summary>
    public SurfaceFinishMap AfterCuts(SparseSdfVolume volume, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(volume);
        cancellationToken.ThrowIfCancellationRequested();
        var updated = new StockSurface(_size, Pitch);
        updated.Scan(volume, this, cancellationToken, forDisplay: true);
        return updated.ToFinishMap();
    }

    private static bool Finite(Vector3 p) =>
        float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z);
    private static Vector3 AxisVector(int axis) => axis switch
    {
        0 => Vector3.UnitX,
        1 => Vector3.UnitY,
        _ => Vector3.UnitZ
    };

    private Vector3 Position(Vector3 grid) => (grid - HalfCell) * _spacing;
    private static float Distance(SparseSdfVolume volume, Vector3 point) =>
        volume.SampleFine(point.X, point.Y, point.Z);

    private Vector3 Gradient(SparseSdfVolume volume, Vector3 p, Vector3 fallback)
    {
        // Keep shading's wider smoothing footprint out of face segmentation.
        float delta = .25f * MathF.Min(volume.VoxelSize, Pitch);
        float Diff(Vector3 dir) => Distance(volume, p + delta * dir) - Distance(volume, p - delta * dir);
        Vector3 n = new(Diff(Vector3.UnitX), Diff(Vector3.UnitY), Diff(Vector3.UnitZ));
        return n.LengthSquared() > 0 ? Vector3.Normalize(n) : fallback;
    }

    private Vector3 CrossingNormal(SparseSdfVolume volume, Vector3 p, Vector3 axis)
    {
        // A max/min join rounds the central gradient over a whole voxel. Use
        // the one-sided continuation with the greater signed displacement:
        // it follows this crossing's sheet instead of the neighboring plane
        // that clips it. Works for both convex crests and concave grooves.
        Vector3 step = axis * volume.VoxelSize;
        float before = Distance(volume, p - step), after = Distance(volume, p + step);
        Vector3 sample = p + (after > -before ? step : -step);
        Vector3 normal = Gradient(volume, sample, axis);
        return Vector3.Dot(normal, axis) > 0 ? normal : axis;
    }

    private void Scan(SparseSdfVolume volume, StockSurface? previous, CancellationToken token, bool forDisplay = false)
    {
        // The physical stock is an analytic box, independent of the brick-aligned
        // volume. The extra sample on each side is a ghost in air. Each edge is
        // visited once, including the boundary of an entirely unmachined part.
        int[] cells = [_nx, _ny, _nz];
        for (int axis = 0; axis < 3; axis++)
        {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            Vector3 dir = AxisVector(axis);
            for (int j = 1; j <= cells[v]; j++)
            {
                token.ThrowIfCancellationRequested();
                for (int i = 1; i <= cells[u]; i++)
                {
                    var low = new Edge(0, 0, 0, axis).Shift(u, i).Shift(v, j);
                    Boundary(low, -dir);
                    Boundary(low.Shift(axis, cells[axis]), dir);
                }
            }
        }

        // Only tiles adjacent to the narrow band can contain an internal
        // crossing. Include a halo to cover trilinear samples at brick seams.
        const int tile = 8;
        HashSet<(int X, int Y, int Z)> candidates = [];
        float brick = volume.VoxelSize * volume.BrickSize;
        Vector3 padding = _spacing + new Vector3(volume.VoxelSize);
        for (int b = 0; b < volume.BrickCount; b++)
        {
            if ((b & 4095) == 0) token.ThrowIfCancellationRequested();
            if (volume.BrickState(b) < 0) continue;
            Vector3 start = brick * new Vector3(b % volume.BricksX, b / volume.BricksX % volume.BricksY,
                b / (volume.BricksX * volume.BricksY));
            Vector3 lo = Vector3.Max(Vector3.Zero, (start - padding) / _spacing / tile);
            Vector3 hi = Vector3.Min((GridSize - Vector3.One) / tile,
                (start + new Vector3(brick) + padding) / _spacing / tile);
            for (int z = (int)lo.Z; z <= hi.Z; z++)
                for (int y = (int)lo.Y; y <= hi.Y; y++)
                    for (int x = (int)lo.X; x <= hi.X; x++)
                        candidates.Add((x, y, z));
        }

        foreach (var (tx, ty, tz) in candidates)
        {
            token.ThrowIfCancellationRequested();
            for (int z = tz * tile + 1; z <= Math.Min((tz + 1) * tile, _nz); z++)
            for (int y = ty * tile + 1; y <= Math.Min((ty + 1) * tile, _ny); y++)
            for (int x = tx * tile + 1; x <= Math.Min((tx + 1) * tile, _nx); x++)
            {
                Vector3 p = Position(new Vector3(x, y, z));
                float a = Distance(volume, p);
                for (int axis = 0; axis < 3; axis++)
                {
                    var edge = new Edge(x, y, z, axis);
                    if (edge.Along >= cells[axis]) continue;
                    Vector3 dir = AxisVector(axis);
                    float b = Distance(volume, Position(edge.Start + dir));
                    if ((a < 0) == (b < 0)) continue;
                    Add(edge, a / (a - b), a < 0 ? dir : -dir, false);
                }
            }
        }

        void Boundary(Edge edge, Vector3 normal)
        {
            Vector3 p = Position(edge.Start + AxisVector(edge.Axis) * .5f);
            float inner = Distance(volume, p - normal * (_spacing[edge.Axis] * .5f));
            if (inner >= 0) return;
            float boundary = Distance(volume, p);
            if (boundary <= 0)
                Add(edge, .5f, normal, true);
            else
                Add(edge, .5f - normal[edge.Axis] * .5f * boundary / (boundary - inner), normal, false);
        }

        void Add(Edge edge, float fraction, Vector3 normal, bool original)
        {
            uint color = 0;
            uint? undercoat = null;
            if (previous != null && previous._index.TryGetValue(edge, out int id))
            {
                ref readonly Crossing old = ref CollectionsMarshal.AsSpan(previous._crossings)[id];
                if (old.Fraction == fraction && old.Positive == (normal[edge.Axis] > 0))
                {
                    color = old.Paint;
                    undercoat = old.Undercoat;
                }
            }

            if (!forDisplay)
            {
                _index.Add(edge, _crossings.Count);
                if (!original)
                    normal = CrossingNormal(volume, Position(edge.Start + AxisVector(edge.Axis) * fraction), normal);
            }
            _crossings.Add(new Crossing(edge, fraction, normal, _crossings.Count, color) { Undercoat = undercoat });
        }
    }
}
