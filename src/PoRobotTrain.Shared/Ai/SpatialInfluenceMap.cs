using System.Numerics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Semantic layers stored in <see cref="SpatialInfluenceMap"/>.
/// </summary>
public enum InfluenceLayer
{
    ObstacleRepulsion = 0,
    CameraVisibility = 1,
    WaypointAttraction = 2,
    SlipPenalty = 3
}

/// <summary>
/// Enhancement #4: Spatial Influence Maps — Walk Sandbox &amp; Obstacle Clearance Field.
/// CPU reference implementation (paired with WGSL WebGPU compute shader in ai_influence_gpu.js).
/// 64x64 4-layer flat float buffer; 10 Hz diffusion/decay, 50 Hz bilinear gradient sampling (&lt;0.01 ms).
/// </summary>
public sealed class SpatialInfluenceMap
{
    public const int LayerCount = 4;
    public int Width { get; }
    public int Height { get; }
    public float CellSizeMeters { get; }
    public float OriginX { get; }
    public float OriginY { get; }

    private float[] _front;
    private float[] _back;

    public SpatialInfluenceMap(int width = 64, int height = 64, float cellSizeMeters = 0.25f)
    {
        Width = Math.Clamp(width, 8, 128);
        Height = Math.Clamp(height, 8, 128);
        CellSizeMeters = MathF.Max(0.05f, cellSizeMeters);
        OriginX = -(Width * CellSizeMeters * 0.5f);
        OriginY = -(Height * CellSizeMeters * 0.5f);

        var total = Width * Height * LayerCount;
        _front = new float[total];
        _back = new float[total];
    }

    public ReadOnlySpan<float> RawBuffer => _front;

    public void Clear()
    {
        Array.Clear(_front);
        Array.Clear(_back);
    }

    public void StampGaussian(InfluenceLayer layer, float worldX, float worldY, float intensity, float radiusMeters)
    {
        var cx = (worldX - OriginX) / CellSizeMeters;
        var cy = (worldY - OriginY) / CellSizeMeters;
        var radCells = MathF.Max(1f, radiusMeters / CellSizeMeters);
        var invTwoSigmaSq = 1f / (2f * radCells * radCells * 0.35f);

        var minX = Math.Max(0, (int)MathF.Floor(cx - radCells));
        var maxX = Math.Min(Width - 1, (int)MathF.Ceiling(cx + radCells));
        var minY = Math.Max(0, (int)MathF.Floor(cy - radCells));
        var maxY = Math.Min(Height - 1, (int)MathF.Ceiling(cy + radCells));
        var layerOffset = (int)layer;

        for (var y = minY; y <= maxY; y++)
        {
            var dy = y - cy;
            for (var x = minX; x <= maxX; x++)
            {
                var dx = x - cx;
                var d2 = (dx * dx) + (dy * dy);
                var val = intensity * MathF.Exp(-d2 * invTwoSigmaSq);
                var idx = ((y * Width) + x) * LayerCount + layerOffset;
                _front[idx] = Math.Clamp(_front[idx] + val, -1f, 1f);
            }
        }
    }

    /// <summary>
    /// Runs one ping-pong 5-point stencil diffusion + exponential decay step across all 4 layers.
    /// </summary>
    public void DiffuseAndDecay(float diffusionRate = 0.18f, float decayRate = 0.94f)
    {
        var diff = Math.Clamp(diffusionRate, 0f, 0.5f);
        var decay = Math.Clamp(decayRate, 0.5f, 1f);

        for (var y = 0; y < Height; y++)
        {
            var yUp = Math.Max(0, y - 1);
            var yDn = Math.Min(Height - 1, y + 1);

            for (var x = 0; x < Width; x++)
            {
                var xLt = Math.Max(0, x - 1);
                var xRt = Math.Min(Width - 1, x + 1);

                var cBase = ((y * Width) + x) * LayerCount;
                var uBase = ((yUp * Width) + x) * LayerCount;
                var dBase = ((yDn * Width) + x) * LayerCount;
                var lBase = ((y * Width) + xLt) * LayerCount;
                var rBase = ((y * Width) + xRt) * LayerCount;

                for (var layer = 0; layer < LayerCount; layer++)
                {
                    var center = _front[cBase + layer];
                    var avgNeighbors = 0.25f * (
                        _front[uBase + layer] +
                        _front[dBase + layer] +
                        _front[lBase + layer] +
                        _front[rBase + layer]);
                    _back[cBase + layer] = (center + diff * (avgNeighbors - center)) * decay;
                }
            }
        }

        (_front, _back) = (_back, _front);
    }

    public float SampleBilinear(InfluenceLayer layer, float worldX, float worldY)
    {
        var gx = Math.Clamp((worldX - OriginX) / CellSizeMeters, 0f, Width - 1.001f);
        var gy = Math.Clamp((worldY - OriginY) / CellSizeMeters, 0f, Height - 1.001f);

        var x0 = (int)gx;
        var y0 = (int)gy;
        var x1 = Math.Min(Width - 1, x0 + 1);
        var y1 = Math.Min(Height - 1, y0 + 1);
        var fx = gx - x0;
        var fy = gy - y0;
        var l = (int)layer;

        var v00 = _front[((y0 * Width) + x0) * LayerCount + l];
        var v10 = _front[((y0 * Width) + x1) * LayerCount + l];
        var v01 = _front[((y1 * Width) + x0) * LayerCount + l];
        var v11 = _front[((y1 * Width) + x1) * LayerCount + l];

        var top = v00 + (fx * (v10 - v00));
        var bot = v01 + (fx * (v11 - v01));
        return top + (fy * (bot - top));
    }

    /// <summary>
    /// Computes net steering gradient at (<paramref name="worldX"/>, <paramref name="worldY"/>)
    /// combining waypoint attraction minus obstacle repulsion and slip penalty.
    /// </summary>
    public Vector2 SampleNetGradient(float worldX, float worldY)
    {
        var eps = CellSizeMeters;
        var px = EvaluatePotential(worldX + eps, worldY);
        var mx = EvaluatePotential(worldX - eps, worldY);
        var py = EvaluatePotential(worldX, worldY + eps);
        var my = EvaluatePotential(worldX, worldY - eps);
        var inv = 1f / (2f * eps);
        return new Vector2((px - mx) * inv, (py - my) * inv);
    }

    public float EvaluatePotential(float worldX, float worldY)
    {
        var attract = SampleBilinear(InfluenceLayer.WaypointAttraction, worldX, worldY);
        var fov = SampleBilinear(InfluenceLayer.CameraVisibility, worldX, worldY);
        var obstacle = SampleBilinear(InfluenceLayer.ObstacleRepulsion, worldX, worldY);
        var slip = SampleBilinear(InfluenceLayer.SlipPenalty, worldX, worldY);
        return attract + (0.25f * fov) - (1.4f * obstacle) - (0.9f * slip);
    }
}
