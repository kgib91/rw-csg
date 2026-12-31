using System.Numerics;
using RW.CSG.Rendering;
using Xunit;

namespace RW.CSG.Tests;

public class StockSurfaceTests
{
    private static readonly Vector3 Size = new(16, 16, 8);
    private static readonly Vector3 Top = new(8, 8, 8);
    private static readonly Vector3 Red = Vector3.UnitX, Green = Vector3.UnitY, Blue = Vector3.UnitZ;
    private static SparseSdfVolume Blank() => new(64, 64, 32, .25f);

    private static void Plunge(SparseSdfVolume volume, float depth, float radius = 3, float x = 8)
    {
        var tool = ToolProfile.FlatEndmill(radius, 15, 256);
        volume.StampBatch([new PathSegment(new(x, 8, 8 - depth), new(x, 8, 8 - depth))],
            0, 1, tool, parallel: false, conservativeCull: false);
    }

    private static SurfaceAnchor Pick(StockSurface surface, Vector3 from, Vector3 direction)
    {
        Assert.True(surface.TryPick(from, direction, out SurfaceAnchor hit), $"No hit from {from} toward {direction}.");
        return hit;
    }

    private static int Face(StockSurface surface, SurfaceAnchor anchor)
    {
        Assert.True(surface.TryResolve(anchor, out int id));
        return id;
    }

    [Fact]
    public void BoxGivesSixIndependentFacesAndPhysicalBoundsIgnorePaddedVolume()
    {
        Vector3 size = new(15.7f, 14.5f, 7.3f);
        var surface = StockSurface.Capture(Blank(), size);
        Assert.Equal(6, surface.FaceCount);
        HashSet<int> ids = [];
        foreach (Vector3 dir in new[] { Red, -Red, Green, -Green, Blue, -Blue })
        {
            var hit = Pick(surface, size * .5f + 20 * dir, -dir);
            Assert.Equal(dir, hit.Normal);
            Assert.True(Vector3.Distance(hit.Point, (dir + Vector3.One) * size * .5f) < 1e-5f);
            Assert.True(ids.Add(Face(surface, hit)));
        }
        Assert.False(surface.TryPick(new(-1, 0, 1), -Red, out _));
        Assert.False(surface.TryResolve(new(new(8, 8, 8), Blue), out _));
        Assert.True(surface.Apply(new(Red, 1, SurfaceScope.Top), out double front));
        Assert.Equal((double)size.X * size.Y, front, 8);
        Assert.True(surface.Apply(new(Blue, 1, SurfaceScope.All, ExposedOnly: true), out double remaining));
        Assert.Equal(front + 2 * ((double)size.X + size.Y) * size.Z, remaining, 8);
        Assert.True(surface.Apply(new(Green, 1, SurfaceScope.All, ExposedOnly: true), out double empty));
        Assert.Equal(0, empty);
    }

    [Fact]
    public void ManualAddAndExcludeUseIndependentConnectedFacesAndRoundTrip()
    {
        var surface = StockSurface.Capture(Blank(), Size);
        var west = Pick(surface, new(-5, 8, 4), Red);
        var bottom = Pick(surface, new(8, 8, -1), Blue);
        Assert.True(surface.Apply(new(Green, 1, SurfaceScope.Sides, Includes: [bottom], Excludes: [west]), out double area));
        Assert.Equal(3 * 16 * 8 + 16 * 16, area);
        var map = surface.ToFinishMap([west]);
        var decoded = SurfaceFinishMap.Decode(map.Encode());
        Assert.True(decoded.IsHighlighted(west.Point, west.Normal, Size));
        Assert.Equal(Vector4.Zero, decoded.Sample(west.Point, west.Normal, Size));
        Assert.Equal(new Vector4(Green, 1), decoded.Sample(new(16, 8, 4), Red, Size));
        Assert.Equal(new Vector4(Green, 1), decoded.Sample(bottom.Point, -Blue, Size));
        Assert.Equal(Vector4.Zero, decoded.Sample(Top, Blue, Size));
        Assert.Throws<InvalidDataException>(() => SurfaceFinishMap.Decode(map.Encode().AsSpan(0, 20)));
        var malformed = map.Encode();
        malformed[^1] = 255;
        Assert.Throws<InvalidDataException>(() => SurfaceFinishMap.Decode(malformed));
    }

    [Fact]
    public void EditableFinishKeepsEqualColorsDistinctAndTransfersOnlyUntouchedSurfaces()
    {
        var volume = Blank();
        var surface = StockSurface.Capture(volume, Size);
        Assert.True(surface.Apply(new(Red, 1, SurfaceScope.Top)));
        Assert.True(surface.Apply(new(Blue, 1, SurfaceScope.Sides)));
        Assert.True(surface.Apply(new(Blue, 1, SurfaceScope.Top | SurfaceScope.Bottom), replaceable: true));
        Plunge(volume, 2);
        var saved = surface.AfterCuts(volume);
        // Original blue side, blue over red and blue over bare are three
        // different palette entries, despite their identical displayed color.
        Assert.Equal(4, saved.PaletteCount);
        Assert.Equal(2, saved.Undercoats.Count);
        Assert.Contains(0xFF0000FFu, saved.Undercoats.Values);
        Assert.Contains(0u, saved.Undercoats.Values);
        Assert.Equal(Vector4.Zero, saved.Sample(Top - 2 * Blue, Blue, Size));
        Assert.Equal(saved.Encode(), SurfaceFinishMap.Decode(saved.Encode()).Encode());
        Assert.True(surface.Apply(new(Green, 1, SurfaceScope.All, true), replaceable: true));
        Assert.DoesNotContain(0xFFFF0000u, surface.ToFinishMap().Undercoats.Values);
    }

    [Fact]
    public void OrderedCoatsLeaveUncutSurfacesIntactAndExposeNewCuts()
    {
        var volume = Blank();
        var first = StockSurface.Capture(volume, Size);
        Assert.True(first.Apply(new(Red, 1, SurfaceScope.Top)));
        Plunge(volume, 2);
        var second = StockSurface.Capture(volume, Size, first);
        var floor = Pick(second, Top + Blue, -Blue);
        Assert.InRange(floor.Point.Z, 5.9f, 6.1f);
        Assert.True(second.Apply(new(Green, .5f, SurfaceScope.All, true)));
        var saved = second.ToFinishMap();
        Vector3 untouched = new(2, 2, 8);
        Assert.Equal(new Vector4(Red, 1), saved.Sample(untouched, Blue, Size));
        Assert.Equal(new Vector4(Green, 128f / 255), saved.Sample(floor.Point, Blue, Size));

        Plunge(volume, 2);
        Assert.Equal(saved.Encode(), second.AfterCuts(volume).Encode());
        Plunge(volume, 3, 1.5f);
        var after = second.AfterCuts(volume);
        var final = StockSurface.Capture(volume, Size, second);
        var newFloor = Pick(final, Top + Blue, -Blue);
        Assert.Equal(Vector4.Zero, after.Sample(newFloor.Point, Blue, Size));
        Assert.Equal(new Vector4(Red, 1), after.Sample(untouched, Blue, Size));
        Assert.Equal(after.Encode(), final.ToFinishMap().Encode());
        Assert.False(final.TryResolve(floor, out _));
        Assert.False(final.Apply(new(Blue, 1, SurfaceScope.All, Includes: [floor])));
        Assert.Single(final.Unresolved);
        Assert.Equal(after.Encode(), final.ToFinishMap().Encode());
        Assert.True(final.Apply(new(Blue, 1, SurfaceScope.All)));
        Assert.Equal(new Vector4(Blue, 1), final.ToFinishMap().Sample(untouched, Blue, Size));
    }

    [Fact]
    public void RoundHoleWallIsConnectedAndHardRimsStopSelection()
    {
        var volume = Blank();
        Plunge(volume, 4);
        var surface = StockSurface.Capture(volume, Size);
        var center = new Vector3(8, 8, 6);
        var wall = Pick(surface, center, Red);
        var floor = Pick(surface, Top + Blue, -Blue);
        int id = Face(surface, wall);
        Assert.Equal(id, Face(surface, Pick(surface, center, -Red)));
        Assert.Equal(id, Face(surface, Pick(surface, center, Green)));
        Assert.NotEqual(id, Face(surface, floor));
        Assert.NotEqual(id, Face(surface, Pick(surface, new(1, 1, 10), -Blue)));
        var copy = surface.Copy();
        Assert.True(copy.Apply(new(Blue, 1, SurfaceScope.Manual, Includes: [wall]), out double area));
        double cylinderWall = 2 * Math.PI * 3 * 4;
        Assert.InRange(area, cylinderWall * .95, cylinderWall * 1.05);
        Assert.True(surface.ToFinishMap().IsEmpty);
        Assert.Equal(new Vector4(Blue, 1), copy.ToFinishMap().Sample(wall.Point, wall.Normal, Size));
        Assert.Equal(Vector4.Zero, copy.ToFinishMap().Sample(floor.Point, floor.Normal, Size));
        Assert.Equal(surface.Fingerprint(id), copy.Fingerprint(id));
    }

    [Fact]
    public void DisconnectedCoplanarIslandsHaveDifferentIdentities()
    {
        var volume = Blank();
        var tool = ToolProfile.FlatEndmill(1, 15, 256);
        volume.StampBatch([new PathSegment(new(8, -1, -1), new(8, 17, -1))], 0, 1, tool);
        var surface = StockSurface.Capture(volume, Size);
        var a = Pick(surface, new(3, 8, 10), -Blue);
        var b = Pick(surface, new(13, 8, 10), -Blue);
        Assert.NotEqual(Face(surface, a), Face(surface, b));
        Assert.False(surface.TryPick(Top + Blue, -Blue, out _));
    }

    [Fact]
    public void BottomSweepRevealsBareWoodWithoutMovingTheTopFinish()
    {
        var volume = Blank();
        var surface = StockSurface.Capture(volume, Size);
        surface.Apply(new(Red, 1, SurfaceScope.Top | SurfaceScope.Bottom));
        volume.StampOriented(new OrientedToolSweep(new(8, 8, 2), new(8, 8, 2), ToolAxisDirection.NegativeZ),
            ToolProfile.FlatEndmill(2, 15, 128));
        var next = StockSurface.Capture(volume, Size, surface);
        var hit = Pick(next, new(8, 8, -1), Blue);
        var map = next.ToFinishMap();
        Assert.InRange(hit.Point.Z, 1.9f, 2.1f);
        Assert.Equal(Vector4.Zero, map.Sample(hit.Point, -Blue, Size));
        Assert.Equal(new Vector4(Red, 1), map.Sample(Top, Blue, Size));
    }

    [Fact]
    public void SmoothHemisphericalReliefIsOneFaceAcrossChangingSlopes()
    {
        var volume = Blank();
        var tool = new ToolProfile(new SweptVolumeStack([
            SweptVolumeSegment.Hemisphere(4), SweptVolumeSegment.Cylinder(4, 12)]));
        volume.StampBatch([new PathSegment(new(8, 8, 4), new(8, 8, 4))], 0, 1, tool);
        var surface = StockSurface.Capture(volume, Size);
        int floor = Face(surface, Pick(surface, Top + Blue, -Blue));
        foreach (Vector3 delta in new[] { Red, -Red, Green, -Green })
        {
            var slope = Pick(surface, Top + Blue + delta * 3.5f, -Blue);
            Assert.InRange(slope.Normal.Z, .25f, .7f);
            Assert.Equal(floor, Face(surface, slope));
        }
        Assert.NotEqual(floor, Face(surface, Pick(surface, new(1, 1, 9), -Blue)));
        var bowl = Pick(surface, Top + Blue, -Blue);
        Assert.True(surface.Apply(new(Red, 1, SurfaceScope.Manual, Includes: [bowl]), out double area));
        double hemisphere = 2 * Math.PI * 4 * 4;
        Assert.InRange(area, hemisphere * .95, hemisphere * 1.05);
    }

    [Fact]
    public void GrainRotationAndOverpaintingUseStockLocalCoordinates()
    {
        var image = new StockTexture(2, 1, [255, 0, 0, 255, 0, 0, 255, 255]);
        var layer = new StockLayer(2, Green, false, 4, image);
        var point = new Vector3(1, 3, 8);
        Assert.Equal(Red, new StockAppearance([layer]).Sample(point, Blue, Size, Green));
        var turned = new StockAppearance([layer with { Rotate90 = true }]);
        Assert.Equal(Blue, turned.Sample(point, Blue, Size, Green));
        Assert.Equal(Blue, turned.Sample(point + new Vector3(4, 4, 0), Blue, Size, Green));
        var surface = StockSurface.Capture(Blank(), Size);
        surface.Apply(new(Green, 1, SurfaceScope.All));
        surface.Apply(new(Red, .5f, SurfaceScope.Top));
        var stained = turned with { Finishes = surface.ToFinishMap() };
        Assert.Equal(Vector3.Lerp(Blue, Red, 128f / 255), stained.Sample(point, Blue, Size, Green));
    }

    [Fact]
    public void CutsAtTheSamePlyInterfaceExposeTheRemainingSideOfTheStack()
    {
        var wood = new StockAppearance([new(1, Red, false, 10), new(2, Green, false, 10)]);
        Vector3 At(float z, Vector3 normal, float height = 6) =>
            wood.Sample(new(2, 2, z), normal, new(4, 4, height), Vector3.Zero);
        Assert.Equal(Red, At(0, -Vector3.UnitZ));
        Assert.Equal(Red, At(1, Vector3.UnitZ));
        Assert.Equal(Green, At(1, -Vector3.UnitZ));
        Assert.Equal(Green, At(3, Vector3.UnitZ));
        Assert.Equal(Red, At(3, -Vector3.UnitZ));
        Assert.Equal(Green, At(6, Vector3.UnitZ));
        Assert.Equal(Red, At(.5f, Vector3.UnitZ, 1.5f));
        Assert.Equal(Green, At(.5f, -Vector3.UnitZ, 1.5f));
    }

    [Fact]
    public void TextureProjectionOrientationFallbackAndLayerRepetition()
    {
        StockTexture Pixel(byte r, byte g, byte b) => new(1, 1, [r, g, b, 255]);
        var face = Pixel(255, 0, 0);
        var side = Pixel(0, 255, 0);
        var end = Pixel(0, 0, 255);
        var bottom = new StockLayer(1, Red, false, 10, face, side, end);
        var upper = new StockLayer(2, Blue, true, 10, face, side, end);
        var appearance = new StockAppearance([bottom, upper]);
        Vector3 Albedo(float z, Vector3 n) => appearance.Sample(new(3, 3, z), n, Size, Vector3.Zero);
        Assert.Equal(Red, Albedo(.5f, Blue));
        Assert.Equal(Green, Albedo(.5f, Green));
        Assert.Equal(Blue, Albedo(2, Green));
        Assert.Equal(Blue, Albedo(3.5f, Red));
        Assert.Equal(Green, Albedo(8, Red));
        Assert.Equal(bottom, appearance.LayerAt(.2f, 1.5f));
        Assert.Equal(upper, appearance.LayerAt(.6f, 1.5f));
        Assert.Equal(upper, appearance.LayerAt(6, 6));
        Vector3 color = new StockAppearance([bottom with { Side = null }]).Sample(Top, Green, Size, Blue);
        Assert.Equal(Red, color);
        Assert.Equal(Green, new StockAppearance([]).Sample(Top, Blue, Size, Green));
        Assert.Equal(Blue, new StockAppearance([new(1, Blue, false, 10)]).Sample(Top, Red, Size, Green));
    }
}
