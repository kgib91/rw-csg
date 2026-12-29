using System.Numerics;
using System.Runtime.InteropServices;

namespace RW.CSG;

public sealed partial class StockSurface
{
    // Compare neighboring normals, never the absolute angle to the picked
    // normal. Following a circular wall can turn through an entire revolution.
    private static readonly float CreaseCosine = MathF.Cos(MathF.PI / 4);

    private void Segment(SparseSdfVolume volume, CancellationToken token)
    {
        Span<Crossing> samples = CollectionsMarshal.AsSpan(_crossings);
        FaceCount = samples.Length;
        for (int id = 0; id < samples.Length; id++)
        {
            if ((id & 4095) == 0) token.ThrowIfCancellationRequested();
            Edge edge = samples[id].Edge;
            for (int axis = 0; axis < 3; axis++)
            {
                if (axis == edge.Axis) continue;
                for (int side = -1; side <= 1; side += 2)
                {
                    // Crossings sharing one grid square form a marching-squares
                    // contour. Do not join points that only share a corner.
                    Edge opposite = edge.Shift(axis, side);
                    Edge left = (side < 0 ? opposite : edge) with { Axis = axis };
                    Edge right = left.Shift(edge.Axis, 1);
                    int other;
                    if (_index.TryGetValue(opposite, out int across))
                    {
                        if (_index.TryGetValue(left, out int l) && _index.TryGetValue(right, out int r))
                        {
                            // Asymptotic decider for the bilinear saddle. On a
                            // tie, leave diagonally touching solids separate.
                            float a = Distance(volume, Position(edge.Start));
                            float b = Distance(volume, Position(edge.Start + AxisVector(edge.Axis)));
                            float c = Distance(volume, Position(opposite.Start));
                            float d = Distance(volume, Position(opposite.Start + AxisVector(edge.Axis)));
                            float det = a * d - b * c;
                            other = det > 0 || det == 0 && a >= 0 ? r : l;
                        }
                        else other = across;
                    }
                    else if (!_index.TryGetValue(left, out other) && !_index.TryGetValue(right, out other))
                        continue;
                    if (other <= id || Vector3.Dot(samples[id].Normal, samples[other].Normal) <= CreaseCosine)
                        continue;
                    int first = Root(samples, id), second = Root(samples, other);
                    if (first == second) continue;
                    samples[Math.Max(first, second)].Face = Math.Min(first, second);
                    FaceCount--;
                }
            }
        }
        for (int i = 0; i < samples.Length; i++) samples[i].Face = Root(samples, i);

        static int Root(Span<Crossing> samples, int id)
        {
            while (id != samples[id].Face)
            {
                samples[id].Face = samples[samples[id].Face].Face;
                id = samples[id].Face;
            }
            return id;
        }
    }

    /// <summary>
    /// Pick the nearest stock hit in part coordinates. The source volume must
    /// still hold the captured geometry while picking. No graphics context needed.
    /// </summary>
    public bool TryPick(Vector3 origin, Vector3 direction, out SurfaceAnchor anchor)
    {
        anchor = default;
        if (_pickVolume is not { } volume || !Finite(origin) || !Finite(direction) ||
            direction.LengthSquared() <= 0) return false;
        direction = Vector3.Normalize(direction);
        float enter = float.NegativeInfinity, leave = float.PositiveInfinity;
        Vector3 entryNormal = default;
        for (int axis = 0; axis < 3; axis++)
        {
            if (direction[axis] == 0)
            {
                if (origin[axis] < 0 || origin[axis] > _size[axis]) return false;
                continue;
            }
            float first = -origin[axis] / direction[axis];
            float last = (_size[axis] - origin[axis]) / direction[axis];
            if (MathF.Min(first, last) > enter)
            {
                enter = MathF.Min(first, last);
                entryNormal = AxisVector(axis) * -MathF.Sign(direction[axis]);
            }
            leave = MathF.Min(leave, MathF.Max(first, last));
        }
        if (leave <= MathF.Max(0, enter)) return false;
        float t = MathF.Max(0, enter);
        Vector3 p = origin + direction * t;
        float d = Distance(volume, p);
        if (d <= 0 && enter >= 0)
        {
            anchor = new SurfaceAnchor(Vector3.Clamp(p, Vector3.Zero, _size), entryNormal);
            return TryResolve(anchor, out _);
        }
        if (d <= 0) return false;
        while (t < leave)
        {
            float previous = t;
            t = MathF.Min(leave, t + MathF.Max(.2f * volume.VoxelSize, .8f * d));
            if (!(t > previous)) return false;
            p = origin + direction * t;
            d = Distance(volume, p);
            if (d > 0) continue;
            for (int step = 0; step < 16; step++)
            {
                float mid = .5f * (previous + t);
                if (Distance(volume, origin + mid * direction) > 0) previous = mid;
                else t = mid;
            }
            p = origin + direction * t;
            anchor = new SurfaceAnchor(p, Gradient(volume, p, -direction));
            return TryResolve(anchor, out _);
        }
        return false;
    }

    /// <summary>Match a nearby compatible crossing. A tie across faces is ambiguous.</summary>
    public bool TryResolve(SurfaceAnchor anchor, out int faceId)
    {
        faceId = -1;
        if (!Finite(anchor.Point) || !Finite(anchor.Normal) || anchor.Normal.LengthSquared() <= 0) return false;
        Vector3 n = Vector3.Normalize(anchor.Normal);
        Vector3 p = anchor.Point / _spacing + HalfCell;
        var cell = new Edge((int)MathF.Floor(p.X), (int)MathF.Floor(p.Y), (int)MathF.Floor(p.Z), 0);
        float best = float.PositiveInfinity, second = float.PositiveInfinity;
        ReadOnlySpan<Crossing> samples = CollectionsMarshal.AsSpan(_crossings);
        for (int axis = 0; axis < 3; axis++)
        {
            int u = axis == 0 ? 1 : 0, v = axis == 2 ? 1 : 2;
            for (int i = 0; i < 4; i++)
            {
                Edge edge = (cell with { Axis = axis }).Shift(u, i & 1).Shift(v, i >> 1);
                if (!_index.TryGetValue(edge, out int id)) continue;
                ref readonly Crossing crossing = ref samples[id];
                float cosine = Vector3.Dot(n, crossing.Normal);
                if (cosine < CreaseCosine) continue;
                Vector3 delta = p - crossing.GridPoint;
                if (MathF.Abs(Vector3.Dot(delta * _spacing, n)) > Pitch * .5f) continue;
                float score = delta.LengthSquared() + 1 - cosine;
                if (score < best)
                {
                    if (faceId != crossing.Face) second = best;
                    best = score;
                    faceId = crossing.Face;
                }
                else if (faceId != crossing.Face) second = MathF.Min(second, score);
            }
        }
        if (faceId >= 0 && second - best > 1e-5f) return true;
        faceId = -1;
        return false;
    }

    /// <summary>
    /// Deterministic signature of the selected component at this pitch. Compare
    /// after a machining edit to detect a component that has split or merged.
    /// </summary>
    public string Fingerprint(int faceId)
    {
        ulong hash = 14695981039346656037;
        int count = 0;
        foreach (ref readonly Crossing crossing in CollectionsMarshal.AsSpan(_crossings))
        {
            if (crossing.Face != faceId) continue;
            count++;
            Edge edge = crossing.Edge;
            Append((uint)edge.X);
            Append((uint)edge.Y);
            Append((uint)edge.Z);
            Append((uint)edge.Axis);
            Append((uint)MathF.Round(crossing.Fraction * 65535));
            Append(crossing.Positive ? 1u : 0);
        }
        if (count == 0) throw new ArgumentOutOfRangeException(nameof(faceId));
        return FormattableString.Invariant($"surface1-{_nx}x{_ny}x{_nz}-{count}-{hash:X16}");

        void Append(uint word) => hash = unchecked((hash ^ word) * 1099511628211);
    }
}
