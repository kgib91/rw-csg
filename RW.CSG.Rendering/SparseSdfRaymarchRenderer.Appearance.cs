using System.Numerics;
using Silk.NET.OpenGL;
using Buffer = System.Buffer;

namespace RW.CSG.Rendering;

public sealed partial class SparseSdfRaymarchRenderer
{
    private uint _layerTexture, _grainTexture, _finishTexture;
    private int _layerSampler, _grainSampler, _finishSampler, _layerCount, _hasFinish, _maxTextureSize;
    private IReadOnlyList<StockLayer>? _loadedLayers;
    private SurfaceFinishMap? _loadedFinish;

    private void InitializeAppearance()
    {
        _layerSampler = _gl.GetUniformLocation(_program, "uLayers");
        _grainSampler = _gl.GetUniformLocation(_program, "uGrain");
        _finishSampler = _gl.GetUniformLocation(_program, "uFinish");
        _layerCount = _gl.GetUniformLocation(_program, "uLayerCount");
        _hasFinish = _gl.GetUniformLocation(_program, "uHasFinish");
        _maxTextureSize = _gl.GetInteger(GetPName.MaxTextureSize);
    }

    private void BindAppearance(StockAppearance? appearance)
    {
        IReadOnlyList<StockLayer>? layers = appearance?.Layers;
        SurfaceFinishMap? finish = appearance?.Finishes;
        _gl.Uniform1(_layerCount, layers?.Count ?? 0);
        _gl.Uniform1(_hasFinish, finish is { IsEmpty: false } ? 1 : 0);
        _gl.Uniform1(_layerSampler, 3);
        _gl.Uniform1(_grainSampler, 4);
        _gl.Uniform1(_finishSampler, 5);
        if (_layerTexture == 0 || !ReferenceEquals(layers, _loadedLayers))
        {
            UploadLayers(layers ?? []);
            _loadedLayers = layers;
        }
        else
        {
            _gl.ActiveTexture(TextureUnit.Texture3);
            _gl.BindTexture(TextureTarget.Texture2D, _layerTexture);
            _gl.ActiveTexture(TextureUnit.Texture4);
            _gl.BindTexture(TextureTarget.Texture2D, _grainTexture);
        }

        _gl.ActiveTexture(TextureUnit.Texture5);
        if (_finishTexture == 0 || !ReferenceEquals(finish, _loadedFinish))
        {
            ReadOnlySpan<uint> words = finish == null ? [0u] : finish.Words.Span;
            int width = Math.Min(_maxTextureSize, words.Length);
            int height = (words.Length + width - 1) / width;
            if (height > _maxTextureSize) throw new InvalidOperationException("Finish map exceeds the GPU texture budget.");
            // Only the final row may be partial. Pad for the rectangular GL texture.
            if (words.Length % width != 0)
            {
                uint[] padded = new uint[checked(width * height)];
                words.CopyTo(padded);
                words = padded;
            }
            Upload2D(ref _finishTexture, width, height, InternalFormat.R32ui,
                PixelFormat.RedInteger, PixelType.UnsignedInt, words, false);
            _loadedFinish = finish;
        }
        else _gl.BindTexture(TextureTarget.Texture2D, _finishTexture);
    }

    private void UnbindAppearance()
    {
        _gl.ActiveTexture(TextureUnit.Texture5);
        _gl.BindTexture(TextureTarget.Texture2D, 0);
        _gl.ActiveTexture(TextureUnit.Texture4);
        _gl.BindTexture(TextureTarget.Texture2D, 0);
        _gl.ActiveTexture(TextureUnit.Texture3);
        _gl.BindTexture(TextureTarget.Texture2D, 0);
    }

    private void DisposeAppearance()
    {
        _gl.DeleteTexture(_layerTexture);
        _gl.DeleteTexture(_grainTexture);
        _gl.DeleteTexture(_finishTexture);
        _loadedLayers = null;
        _loadedFinish = null;
    }

    private void UploadLayers(IReadOnlyList<StockLayer> layers)
    {
        // Preserve original image resolutions. A one-texel wrap border on each
        // side lets bilinear filtering repeat without bleeding across the atlas.
        Dictionary<StockTexture, Vector4> regions = [];
        foreach (StockLayer layer in layers)
        {
            layer.Validate();
            if (layer.Face != null) regions.TryAdd(layer.Face, default);
            if (layer.Side != null) regions.TryAdd(layer.Side, default);
            if (layer.End != null) regions.TryAdd(layer.End, default);
        }
        if (layers.Count > _maxTextureSize) throw new InvalidOperationException("Too many stock layers.");
        int x = 0, y = 0, row = 0, width = 1;
        foreach (StockTexture image in regions.Keys.OrderByDescending(t => t.Height).ToArray())
        {
            image.Validate();
            if (x + image.Width + 2 > _maxTextureSize)
            {
                x = 0;
                y += row;
                row = 0;
            }
            if (image.Width + 2 > _maxTextureSize || y + image.Height + 2 > _maxTextureSize)
                throw new InvalidOperationException("Stock texture atlas exceeds the GPU texture budget.");
            regions[image] = new Vector4(x + 1, y + 1, image.Width, image.Height);
            row = Math.Max(row, image.Height + 2);
            x += image.Width + 2;
            width = Math.Max(width, x);
        }
        int height = Math.Max(1, y + row);
        byte[] pixels = new byte[checked(width * height * 4)];
        foreach (var (image, bounds) in regions)
        {
            for (int j = -1; j <= image.Height; j++)
            {
                int source = ((j + image.Height) % image.Height) * image.Width * 4;
                int destination = (((int)bounds.Y + j) * width + (int)bounds.X) * 4;
                Buffer.BlockCopy(image.Rgba, source, pixels, destination, image.Width * 4);
                Buffer.BlockCopy(image.Rgba, source + (image.Width - 1) * 4, pixels, destination - 4, 4);
                Buffer.BlockCopy(image.Rgba, source, pixels, destination + image.Width * 4, 4);
            }
        }

        var data = new Vector4[5 * Math.Max(1, layers.Count)];
        float sum = 0;
        for (int i = 0; i < layers.Count; i++)
        {
            StockLayer layer = layers[i];
            sum += layer.Thickness;
            data[i * 5] = new Vector4(sum, layer.TileMm, layer.Rotate90 ? 1 : 0, 0);
            data[i * 5 + 1] = new Vector4(layer.Color, 1);
            data[i * 5 + 2] = Region(layer.Face);
            data[i * 5 + 3] = Region(layer.Side ?? layer.Face);
            data[i * 5 + 4] = Region(layer.End ?? layer.Face);
        }

        _gl.ActiveTexture(TextureUnit.Texture3);
        Upload2D<Vector4>(ref _layerTexture, 5, Math.Max(1, layers.Count), InternalFormat.Rgba32f,
            PixelFormat.Rgba, PixelType.Float, data, false);
        _gl.ActiveTexture(TextureUnit.Texture4);
        Upload2D<byte>(ref _grainTexture, width, height, InternalFormat.Rgba8,
            PixelFormat.Rgba, PixelType.UnsignedByte, pixels, true);

        Vector4 Region(StockTexture? image) => image == null ? default : regions[image];
    }

    private unsafe void Upload2D<T>(ref uint texture, int width, int height, InternalFormat format,
        PixelFormat pixels, PixelType type, ReadOnlySpan<T> data, bool linear) where T : unmanaged
    {
        if (texture == 0) texture = _gl.GenTexture();
        _gl.BindTexture(TextureTarget.Texture2D, texture);
        int filter = (int)(linear ? TextureMinFilter.Linear : TextureMinFilter.Nearest);
        _gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, filter);
        _gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, filter);
        fixed (T* ptr = data)
            _gl.TexImage2D(TextureTarget.Texture2D, 0, format, (uint)width, (uint)height, 0, pixels, type, ptr);
    }

    private const string AppearanceShader = """

uniform sampler2D uLayers;
uniform sampler2D uGrain;
uniform usampler2D uFinish;
uniform int uLayerCount;
uniform int uHasFinish;

vec3 grain(int layer, int projection, vec2 uv, vec3 baseColor)
{
    vec4 rect = texelFetch(uLayers, ivec2(projection, layer), 0);
    if (rect.z == 0.0) return baseColor;
    vec2 texels = rect.xy + fract(uv) * rect.zw;
    return textureLod(uGrain, texels / vec2(textureSize(uGrain, 0)), 0.0).rgb;
}

vec3 substrateAt(vec3 p, vec3 n)
{
    if (uLayerCount == 0) return uMaterialColor.rgb;
    float total = texelFetch(uLayers, ivec2(0, uLayerCount - 1), 0).x;
    float z = clamp(p.z, 0.0, uStock.z);
    if (uStock.z < total) z = z / uStock.z * total;
    bool underside = n.z < 0.0;
    float cycle = underside || z == 0.0 ? floor(z / total) : ceil(z / total) - 1.0;
    float depth = z - cycle * total;
    int layer = 0;
    vec3 info = texelFetch(uLayers, ivec2(0, layer), 0).xyz;
    while (layer < uLayerCount - 1 && (depth > info.x || (underside && depth == info.x)))
    {
        layer++;
        info = texelFetch(uLayers, ivec2(0, layer), 0).xyz;
    }
    if (info.z > 0.0)
    {
        p.xy = vec2(p.y, -p.x);
        n.xy = vec2(n.y, -n.x);
    }
    p /= info.y;
    vec3 weights = n * n;
    weights *= weights;
    weights /= max(dot(weights, vec3(1.0)), 1e-12);
    vec3 base = texelFetch(uLayers, ivec2(1, layer), 0).rgb;
    return grain(layer, 2, p.xy, base) * weights.z
         + grain(layer, 3, p.xz, base) * weights.y
         + grain(layer, 4, p.yz, base) * weights.x;
}

uint finishWord(int i)
{
    int width = textureSize(uFinish, 0).x;
    return texelFetch(uFinish, ivec2(i % width, i / width), 0).r;
}

// GLSL 3.30 has no bitCount intrinsic.
int rank32(uint v)
{
    v = v - ((v >> 1u) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2u) & 0x33333333u);
    return int((((v + (v >> 4u)) & 0x0f0f0f0fu) * 0x01010101u) >> 24u);
}

vec3 stockAppearance(vec3 point, vec3 normal)
{
    vec3 base = substrateAt(point, normal);
    if (uHasFinish == 0) return base;

    ivec3 cells = ivec3(finishWord(1), finishWord(2), finishWord(3));
    ivec3 blocks = (cells + 5) / 4;
    int directory = int(finishWord(5));
    vec3 grid = clamp(point / uStock, vec3(0.0), vec3(1.0)) * vec3(cells) + 0.5;
    float best = 4.0;
    uint value = 0u;
    for (int axis = 0; axis < 3; ++axis)
    {
        for (int i = 0; i < 4; ++i)
        {
            ivec3 q = ivec3(grid);
            q[axis == 0 ? 1 : 0] += i & 1;
            q[axis == 2 ? 1 : 2] += i >> 1;
            ivec3 b = q / 4;
            int block = int(finishWord(directory + b.x + blocks.x * (b.y + blocks.y * b.z)));
            if (block == 0) continue;
            int slot = q.x % 4 + 4 * (q.y % 4) + 16 * (q.z % 4) + 64 * axis;
            int pair = block + 2 * (slot / 32);
            uint mask = finishWord(pair);
            uint bit = 1u << uint(slot % 32);
            if ((mask & bit) == 0u) continue;
            uint edge = finishWord(int(finishWord(pair + 1)) + rank32(mask & (bit - 1u)));
            if (((edge & 256u) == 0u ? -1.0 : 1.0) * normal[axis] < 0.0) continue;
            vec3 delta = vec3(q) - grid;
            delta[axis] += float(edge & 255u) / 255.0;
            float dist = dot(delta, delta);
            if (dist < best) { best = dist; value = edge; }
        }
    }
    uint rgba = finishWord(8 + int(value >> 10u));
    vec4 coat = vec4(rgba & 255u, (rgba >> 8u) & 255u, (rgba >> 16u) & 255u, rgba >> 24u) / 255.0;
    vec3 color = mix(base, coat.rgb, coat.a);
    if ((value & 512u) != 0u) color = mix(color, vec3(0.1, 0.75, 1.0), 0.55);
    return color;
}

""";
}
