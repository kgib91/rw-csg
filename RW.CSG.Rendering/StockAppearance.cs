using System.Numerics;

namespace RW.CSG.Rendering;

/// <summary>Immutable, tightly packed RGBA8 pixels. The first row is at V=0.</summary>
public sealed record StockTexture(int Width, int Height, byte[] Rgba)
{
    internal void Validate()
    {
        if (Width < 1 || Height < 1 || Rgba == null || (long)Width * Height * 4 != Rgba.Length)
            throw new ArgumentException("Stock textures require tightly packed RGBA8 pixels.");
    }

    internal Vector3 Repeat(Vector2 uv)
    {
        int w = Width, h = Height;
        float x = (uv.X - MathF.Floor(uv.X)) * w - .5f;
        float y = (uv.Y - MathF.Floor(uv.Y)) * h - .5f;
        int u = (int)MathF.Floor(x), v = (int)MathF.Floor(y);
        return Vector3.Lerp(Vector3.Lerp(Pixel(u, v), Pixel(u + 1, v), x - u),
            Vector3.Lerp(Pixel(u, v + 1), Pixel(u + 1, v + 1), x - u), y - v);

        Vector3 Pixel(int i, int j)
        {
            int offset = (((j + h) % h) * w + (i + w) % w) * 4;
            return new Vector3(Rgba[offset], Rgba[offset + 1], Rgba[offset + 2]) / 255;
        }
    }
}

/// <summary>Bottom-up lamina in mm. Textures map to grain-local XY, XZ, YZ.</summary>
public sealed record StockLayer(float Thickness, Vector3 Color, bool Rotate90, float TileMm,
    StockTexture? Face = null, StockTexture? Side = null, StockTexture? End = null)
{
    internal void Validate()
    {
        if (!float.IsFinite(Thickness) || Thickness <= 0 || !float.IsFinite(TileMm) || TileMm <= 0)
            throw new ArgumentException("Layer thickness and texture pitch must be finite positive millimetres.");
    }
}

/// <summary>Immutable render data. Replace the layer list or finish map when its contents change.</summary>
public sealed record StockAppearance(IReadOnlyList<StockLayer> Layers, SurfaceFinishMap? Finishes = null)
{
    /// <summary>Match the shader's stock-local albedo for thumbnails and CPU previews.</summary>
    public Vector3 Sample(Vector3 point, Vector3 normal, Vector3 stockSize, Vector3 fallback)
    {
        Vector3 color = fallback;
        if (Layers.Count > 0)
        {
            StockLayer layer = LayerAt(point.Z, stockSize.Z, normal.Z);
            Vector3 p = point;
            Vector3 n = normal;
            if (layer.Rotate90)
            {
                p = new(p.Y, -p.X, p.Z);
                n = new(n.Y, -n.X, n.Z);
            }
            p /= layer.TileMm;
            Vector3 weight = n * n;
            weight *= weight;
            weight /= MathF.Max(weight.X + weight.Y + weight.Z, 1e-12f);
            Vector3 broad = layer.Face?.Repeat(new(p.X, p.Y)) ?? layer.Color;
            Vector3 side = (layer.Side ?? layer.Face)?.Repeat(new(p.X, p.Z)) ?? layer.Color;
            Vector3 end = (layer.End ?? layer.Face)?.Repeat(new(p.Y, p.Z)) ?? layer.Color;
            color = end * weight.X + side * weight.Y + broad * weight.Z;
        }
        if (Finishes is not { IsEmpty: false }) return color;
        Vector4 coat = Finishes.Sample(point, normal, stockSize);
        return Vector3.Lerp(color, new Vector3(coat.X, coat.Y, coat.Z), coat.W);
    }

    public StockLayer LayerAt(float z, float height, float normalZ = 1)
    {
        if (Layers.Count == 0) throw new InvalidOperationException("No layers supplied.");
        float sum = 0;
        foreach (StockLayer layer in Layers)
        {
            layer.Validate();
            sum += layer.Thickness;
        }
        float depth = Math.Clamp(z, 0, height);
        if (height < sum) depth = depth / height * sum;
        // Use half-open intervals facing into the solid. An underside exposes
        // the ply above an interface, an upward-facing pocket the ply below.
        bool underside = normalZ < 0;
        float cycle = underside || depth == 0 ? MathF.Floor(depth / sum) : MathF.Ceiling(depth / sum) - 1;
        depth -= cycle * sum;
        float edge = 0;
        foreach (StockLayer layer in Layers)
        {
            edge += layer.Thickness;
            if (depth < edge || (!underside && depth == edge)) return layer;
        }
        return Layers[^1];
    }
}
