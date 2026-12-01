//! Port of src/height_field.c: the height field shape. A grid of compressed heights with two
//! triangles per cell, queried by walking the cells instead of a tree.
//!
//! Convention
//!
//!   index = row * columnCount + column
//!   height = minHeight + heightScale * compressedHeights[index];
//!
//!   column = index % columnCount;
//!   row = index / columnCount;
//!
//!   x-axis : columns
//!   z-axis : rows
//!
//!   00 --- 01 --- 02 --- 03 X
//!   |  0   |  1   |  2   |
//!   04 --- 05 --- 06 --- 07
//!   |  3   |  4   |  5   |
//!   08 --- 09 --- 10 --- 11
//!   |  6   |  7   |  8   |
//!   12 --- 13 --- 14 --- 15
//!   Z
//!
//! The quads exist before the column and row ends: row < rowCount - 1 and column < columnCount - 1
//!   quadIndex = row * (columnCount - 1) + column
//!
//! Quad origin index from quad index (needs row):
//!   index = quadIndex + row * columnCount
//!
//! Triangle index is related to the quad index
//!   triangleIndex = 2 * quadIndex + (0/1)
//!   quadIndex = triangleIndex / 2
//!
//! Row and column from quad index:
//!   row = quadIndex / (columnCount - 1)
//!   column = quadIndex - row * (columnCount - 1)
//!
//! The triangle diagonal is fixed.
//!
//!   triangle0 = {00, 04, 01} -> {11, 21, 12}
//!   triangle1 = {04, 05, 01} -> {22, 12, 21}
//!
//!   11      12
//!   00 ---- 01
//!   |     / |
//!   | 0 / 1 | 1
//!   | /     |
//!   04 ---- 05
//!   21     22
//!
//! For adjacency we have
//!
//!      NA
//!      00 ---- 01 ---- 02
//!      |     / |     / |
//!   NA | 0 / 1 | 2 / 3 |
//!      | /     | /     |
//!      04 ---- 05 ---- 06
//!      |     / |     / |
//!   NA | 6 / 7 | 8 / 9 |
//!      | /     | /     |
//!      08 ---- 09 ---- 10
//!
//!      0: NA, NA, 1
//!      1: 0, 6, 2
//!
//! Triangle layouts
//!
//!      11  3  12
//!      1 ----  3
//!      |     /
//!    1 | 0 / 2
//!      | /
//!      2
//!      21
//!
//!             12
//!             2
//!           / |
//!       2 / 1 | 1
//!       /     |
//!      3 ---- 1
//!      21  3  22
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

const Vec3 = c.b3Vec3;
const AABB = c.b3AABB;
const Plane = c.b3Plane;
const HeightField = c.b3HeightFieldData;

const flt_max = std.math.floatMax(f32);
const hole: u8 = c.B3_HEIGHT_FIELD_HOLE;
const flat_vertex: u8 = c.b3_flatVertex;
const concave_vertex: u8 = c.b3_concaveVertex;

// constants.h scales these by b3GetLengthUnitsPerMeter() at run time, so translate-c cannot
// make them comptime constants.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

fn maxAABBMargin() f32 {
    return 0.05 * c.b3GetLengthUnitsPerMeter();
}

fn ix(i: c_int) usize {
    return @intCast(i);
}

fn toFloat(i: c_int) f32 {
    return @floatFromInt(i);
}

/// (int)floorf(x)
fn floorInt(x: f32) c_int {
    return @intFromFloat(@floor(x));
}

/// b3Alloc of `n` T. Null for n == 0, as b3Alloc(0).
fn alloc(comptime T: type, n: c_int) [*c]T {
    return @ptrCast(@alignCast(c.b3Alloc(ix(n) * @sizeOf(T))));
}

fn free(comptime T: type, mem: [*c]T, n: c_int) void {
    c.b3Free(@ptrCast(mem), ix(n) * @sizeOf(T));
}

/// A stack buffer left uninitialized as in the C: ReleaseSafe would otherwise fill
/// `undefined` with 0xaa.
inline fn uninit(comptime T: type) T {
    @setRuntimeSafety(false);
    var s: T = undefined;
    _ = &s;
    return s;
}

// simd_sse2.h's b3V32 helpers: translate-c cannot take their _mm shuffles.
const V4 = @Vector(4, f32);

/// b3LoadV: {x, y, z, 0}
inline fn loadV(v: Vec3) V4 {
    return .{ v.x, v.y, v.z, 0 };
}

const intersectRayTriangle = base.intersectRayTriangle;
const testBoundsTriangleOverlap = base.testBoundsTriangleOverlap;

/// fopen's FILE*: [*c]FILE where FILE is a struct (MSVCRT, macOS), ?*FILE where
/// it is opaque (glibc), which a [*c] cannot point to.
const File = @typeInfo(@TypeOf(c.fopen)).@"fn".return_type.?;

/// _mm_min_ps
inline fn minV(a: V4, b: V4) V4 {
    return @select(f32, a < b, a, b);
}

/// _mm_max_ps
inline fn maxV(a: V4, b: V4) V4 {
    return @select(f32, a > b, a, b);
}

fn gridPoint(heights: [*]const f32, columnCount: c_int, scale: Vec3, row: c_int, column: c_int) Vec3 {
    return c.b3Mul(scale, .{ .x = toFloat(column), .y = heights[ix(row * columnCount + column)], .z = toFloat(row) });
}

fn gridTriangleNormal(heights: [*]const f32, columnCount: c_int, scale: Vec3, row: c_int, column: c_int, odd: bool) Vec3 {
    const point11 = gridPoint(heights, columnCount, scale, row, column);
    const point12 = gridPoint(heights, columnCount, scale, row, column + 1);
    const point21 = gridPoint(heights, columnCount, scale, row + 1, column);
    const point22 = gridPoint(heights, columnCount, scale, row + 1, column + 1);

    const v1 = if (odd) point22 else point11;
    const v2 = if (odd) point12 else point21;
    const v3 = if (odd) point21 else point12;
    return c.b3Normalize(c.b3Cross(c.b3Sub(v2, v1), c.b3Sub(v3, v1)));
}

/// The concave and inverse concave flags of the edge a triangle (plane) shares with a
/// neighbor triangle (its normal, and its vertex off the shared edge).
fn edgeFlags(plane: Plane, point: Vec3, normal: Vec3, concave: c_int, inverseConcave: c_int) c_int {
    const cos5Deg: f32 = 0.9962;
    const separation = c.b3PlaneSeparation(plane, point);
    const cosAngle = c.b3Dot(plane.normal, normal);

    var flags: c_int = 0;
    if (separation > 0.0 or cosAngle > cos5Deg) {
        flags |= concave;
    }
    if (separation < 0.0 or cosAngle > cos5Deg) {
        flags |= inverseConcave;
    }
    return flags;
}

// Mark vertices as flat or concave.
fn markGridEdge(vertexFlags: [*c]u8, index1: c_int, index2: c_int, point1: Vec3, point2: Vec3, normal1: Vec3, normal2: Vec3, clockwise: bool) void {
    const outward = c.b3Cross(c.b3Normalize(c.b3Sub(point2, point1)), normal1);
    const angle = c.b3Atan2(c.b3Dot(normal2, outward), c.b3Dot(normal2, normal1));

    // Quantize to match the mesh rule.
    const quantized = c.b3QuantizeEdgeAngle(if (clockwise) -angle else angle);

    if (quantized != 0) {
        vertexFlags[ix(index1)] &= ~flat_vertex;
        vertexFlags[ix(index2)] &= ~flat_vertex;
    }

    if (quantized < 0) {
        vertexFlags[ix(index1)] |= concave_vertex;
        vertexFlags[ix(index2)] |= concave_vertex;
    }
}

fn markGridBoundary(vertexFlags: [*c]u8, index1: c_int, index2: c_int) void {
    vertexFlags[ix(index1)] &= ~flat_vertex;
    vertexFlags[ix(index2)] &= ~flat_vertex;
}

pub export fn b3CreateHeightField(data: *const c.b3HeightFieldDef) *HeightField {
    const columnCount = data.countX;
    const rowCount = data.countZ;

    const heightCount = columnCount * rowCount;
    base.assert(heightCount >= 4);

    // b3HeightFieldDef documents that every scale component must be positive, but nothing
    // enforced it. A zero-initialized def -- the natural thing to write before
    // b3DefaultHeightFieldDef existed -- multiplies every bound and vertex below by zero and
    // yields a field collapsed onto the origin, with no other symptom.
    base.assert(data.scale.x > 0.0 and data.scale.y > 0.0 and data.scale.z > 0.0);

    const cellCount = (columnCount - 1) * (rowCount - 1);
    const triangleCount = 2 * cellCount;

    // Single blob: struct followed by the height, material, and flag arrays. Layout
    // mirrors b3HullData/b3MeshData so the recording path can copy it with one memcpy.
    var byteCount = c.b3AlignUp8(@sizeOf(HeightField));
    const heightsOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(heightCount) * @sizeOf(u16));
    const materialOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(cellCount) * @sizeOf(u8));
    const flagsOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(triangleCount) * @sizeOf(u8));
    const vertexFlagOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(@divTrunc(heightCount + 7, 8)));

    // Zero the whole blob so alignment padding is defined. The construction-time hash
    // sweeps raw bytes and would otherwise pick up uninitialized padding.
    const blob: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);
    @memset(blob[0..byteCount], 0);
    const hf: *HeightField = @ptrCast(@alignCast(blob));

    hf.version = c.B3_HEIGHT_FIELD_VERSION;
    hf.byteCount = @intCast(byteCount);
    hf.scale = data.scale;
    hf.columnCount = columnCount;
    hf.rowCount = rowCount;
    hf.heightsOffset = heightsOffset;
    hf.materialOffset = materialOffset;
    hf.flagsOffset = flagsOffset;
    hf.vertexFlagOffset = vertexFlagOffset;
    hf.clockwise = @intFromBool(data.clockwiseWinding);

    const compressedHeights: [*]u16 = @ptrCast(@alignCast(blob + ix(heightsOffset)));
    const materialIndices: [*]u8 = blob + ix(materialOffset);
    const flags: [*]u8 = blob + ix(flagsOffset);

    base.assert(data.globalMinimumHeight <= data.globalMaximumHeight);
    hf.minHeight = data.globalMinimumHeight;
    hf.maxHeight = data.globalMaximumHeight;

    const height = c.b3MaxFloat(hf.maxHeight - hf.minHeight, linearSlop());
    hf.heightScale = height / @as(f32, std.math.maxInt(u16));

    var lowerHeightBound = hf.maxHeight;
    var upperHeightBound = hf.minHeight;

    const invHeightScale = 1.0 / hf.heightScale;
    for (0..ix(heightCount)) |i| {
        const clampedHeight = c.b3ClampFloat(data.heights[i], hf.minHeight, hf.maxHeight);
        const scaledHeight = (clampedHeight - hf.minHeight) * invHeightScale;
        compressedHeights[i] = @intFromFloat(c.b3MinFloat(scaledHeight, @as(f32, std.math.maxInt(u16))));

        lowerHeightBound = c.b3MinFloat(lowerHeightBound, clampedHeight);
        upperHeightBound = c.b3MaxFloat(upperHeightBound, clampedHeight);
    }

    // Use decompressed heights for accurate convexity metrics.
    const heights = alloc(f32, heightCount);
    for (0..ix(heightCount)) |i| {
        heights[i] = hf.minHeight + hf.heightScale * @as(f32, @floatFromInt(compressedHeights[i]));
    }

    for (0..ix(cellCount)) |i| {
        materialIndices[i] = if (data.materialIndices != null) data.materialIndices[i] else 0;
    }

    hf.aabb.lowerBound = .{ .x = 0.0, .y = hf.scale.y * lowerHeightBound, .z = 0.0 };
    hf.aabb.upperBound = .{
        .x = hf.scale.x * toFloat(hf.columnCount - 1),
        .y = hf.scale.y * upperHeightBound,
        .z = hf.scale.z * toFloat(hf.rowCount - 1),
    };

    const scale = hf.scale;

    var row: c_int = 0;
    while (row < rowCount - 1) : (row += 1) {
        var column: c_int = 0;
        while (column < columnCount - 1) : (column += 1) {
            // todo compute convexity flags
            // This requires a couple things
            // - determine all 3 adjacent triangles for each triangle
            // - consider clockwise winding
            // - consider borders where there is no adjacent triangle

            const cellIndex = row * (columnCount - 1) + column;
            if (materialIndices[ix(cellIndex)] == hole) {
                continue;
            }

            // triangle 0 : 11, 21, 12 and triangle 1 : 22, 12, 21
            const point11 = gridPoint(heights, columnCount, scale, row, column);
            const point12 = gridPoint(heights, columnCount, scale, row, column + 1);
            const point21 = gridPoint(heights, columnCount, scale, row + 1, column);
            const point22 = gridPoint(heights, columnCount, scale, row + 1, column + 1);
            const plane1 = c.b3MakePlaneFromPoints(point11, point21, point12);
            const plane2 = c.b3MakePlaneFromPoints(point22, point12, point21);

            // The diagonal both triangles share
            const diagonal = edgeFlags(plane1, point22, plane2.normal, c.b3_concaveEdge2, c.b3_inverseConcaveEdge2);
            var flags1 = diagonal;
            var flags2 = diagonal;

            // top: triangle 1 of the cell above
            if (row > 0 and materialIndices[ix((row - 1) * (columnCount - 1) + column)] != hole) {
                const n = gridTriangleNormal(heights, columnCount, scale, row - 1, column, true);
                const point = gridPoint(heights, columnCount, scale, row - 1, column + 1);
                flags1 |= edgeFlags(plane1, point, n, c.b3_concaveEdge3, c.b3_inverseConcaveEdge3);
            }

            // bottom: triangle 0 of the cell below
            if (row + 1 < rowCount - 1 and materialIndices[ix((row + 1) * (columnCount - 1) + column)] != hole) {
                const n = gridTriangleNormal(heights, columnCount, scale, row + 1, column, false);
                const point = gridPoint(heights, columnCount, scale, row + 2, column);
                flags2 |= edgeFlags(plane2, point, n, c.b3_concaveEdge3, c.b3_inverseConcaveEdge3);
            }

            // left: triangle 1 of the cell to the left
            if (column - 1 >= 0 and materialIndices[ix(row * (columnCount - 1) + column - 1)] != hole) {
                const n = gridTriangleNormal(heights, columnCount, scale, row, column - 1, true);
                const point = gridPoint(heights, columnCount, scale, row + 1, column - 1);
                flags1 |= edgeFlags(plane1, point, n, c.b3_concaveEdge1, c.b3_inverseConcaveEdge1);
            }

            // right: triangle 0 of the cell to the right
            if (column + 1 < columnCount - 1 and materialIndices[ix(row * (columnCount - 1) + column + 1)] != hole) {
                const n = gridTriangleNormal(heights, columnCount, scale, row, column + 1, false);
                const point = gridPoint(heights, columnCount, scale, row, column + 2);
                flags2 |= edgeFlags(plane2, point, n, c.b3_concaveEdge1, c.b3_inverseConcaveEdge1);
            }

            flags[ix(2 * cellIndex)] = @intCast(flags1);
            flags[ix(2 * cellIndex + 1)] = @intCast(flags2);
        }
    }

    // b3MeshVertexFlags
    const vertexFlags = alloc(u8, heightCount);
    for (0..ix(heightCount)) |i| {
        vertexFlags[i] = flat_vertex;
    }

    const clockwise = hf.clockwise != 0;
    const cellColumnCount = columnCount - 1;
    const cellRowCount = rowCount - 1;

    row = 0;
    while (row < rowCount) : (row += 1) {
        var column: c_int = 0;
        while (column < columnCount) : (column += 1) {
            const index = row * columnCount + column;
            const point = gridPoint(heights, columnCount, scale, row, column);

            if (column < cellColumnCount) {
                const below = row < cellRowCount and materialIndices[ix(row * cellColumnCount + column)] != hole;
                const above = row > 0 and materialIndices[ix((row - 1) * cellColumnCount + column)] != hole;
                if (below and above) {
                    const next = gridPoint(heights, columnCount, scale, row, column + 1);
                    const normal1 = gridTriangleNormal(heights, columnCount, scale, row, column, false);
                    const normal2 = gridTriangleNormal(heights, columnCount, scale, row - 1, column, true);
                    markGridEdge(vertexFlags, index + 1, index, next, point, normal1, normal2, clockwise);
                } else if (below or above) {
                    markGridBoundary(vertexFlags, index, index + 1);
                }
            }

            if (row < cellRowCount) {
                const right = column < cellColumnCount and materialIndices[ix(row * cellColumnCount + column)] != hole;
                const left = column > 0 and materialIndices[ix(row * cellColumnCount + column - 1)] != hole;
                if (right and left) {
                    const next = gridPoint(heights, columnCount, scale, row + 1, column);
                    const normal1 = gridTriangleNormal(heights, columnCount, scale, row, column, false);
                    const normal2 = gridTriangleNormal(heights, columnCount, scale, row, column - 1, true);
                    markGridEdge(vertexFlags, index, index + columnCount, point, next, normal1, normal2, clockwise);
                } else if (right or left) {
                    markGridBoundary(vertexFlags, index, index + columnCount);
                }
            }

            if (row < cellRowCount and column < cellColumnCount and
                materialIndices[ix(row * cellColumnCount + column)] != hole)
            {
                const point21 = gridPoint(heights, columnCount, scale, row + 1, column);
                const point12 = gridPoint(heights, columnCount, scale, row, column + 1);
                const normal1 = gridTriangleNormal(heights, columnCount, scale, row, column, false);
                const normal2 = gridTriangleNormal(heights, columnCount, scale, row, column, true);
                markGridEdge(vertexFlags, index + columnCount, index + 1, point21, point12, normal1, normal2, clockwise);
            }
        }
    }

    const vertexBits: [*]u8 = blob + ix(vertexFlagOffset);
    for (0..ix(heightCount)) |i| {
        if (vertexFlags[i] == 0) {
            vertexBits[i >> 3] |= @as(u8, 1) << @intCast(i & 7);
        }
    }

    free(u8, vertexFlags, heightCount);
    free(f32, heights, heightCount);

    hf.hash = 0;
    hf.hash = c.b3Hash64NonZero(blob, hf.byteCount);

    return hf;
}

// Decode the four corner vertices of a height field cell into local space.
// Output order matches the index naming used throughout this file:
// corners[0] = (column, row), corners[1] = (column + 1, row),
// corners[2] = (column, row + 1), corners[3] = (column + 1, row + 1).
inline fn cellCorners(hf: *const HeightField, row: c_int, column: c_int) [4]Vec3 {
    base.assert(0 <= row and row < hf.rowCount - 1 and 0 <= column and column < hf.columnCount - 1);

    const columnCount = hf.columnCount;
    const index11 = row * columnCount + column;
    const index12 = index11 + 1;
    const index21 = (row + 1) * columnCount + column;
    const index22 = index21 + 1;

    const minHeight = hf.minHeight;
    const heightScale = hf.heightScale;
    const heights = c.b3GetHeightFieldCompressedHeights(hf);

    const height11 = minHeight + heightScale * @as(f32, @floatFromInt(heights[ix(index11)]));
    const height12 = minHeight + heightScale * @as(f32, @floatFromInt(heights[ix(index12)]));
    const height21 = minHeight + heightScale * @as(f32, @floatFromInt(heights[ix(index21)]));
    const height22 = minHeight + heightScale * @as(f32, @floatFromInt(heights[ix(index22)]));

    const x1 = toFloat(column);
    const x2 = toFloat(column + 1);
    const z1 = toFloat(row);
    const z2 = toFloat(row + 1);

    const scale = hf.scale;
    return .{
        c.b3Mul(scale, .{ .x = x1, .y = height11, .z = z1 }),
        c.b3Mul(scale, .{ .x = x2, .y = height12, .z = z1 }),
        c.b3Mul(scale, .{ .x = x1, .y = height21, .z = z2 }),
        c.b3Mul(scale, .{ .x = x2, .y = height22, .z = z2 }),
    };
}

/// The bounds of a cell's corners, in the C's argument order (b3Min keeps the second operand
/// on ties, so the order decides signed zeros).
inline fn cellBounds(point11: Vec3, point12: Vec3, point21: Vec3, point22: Vec3) AABB {
    return .{
        .lowerBound = c.b3Min(c.b3Min(point11, point12), c.b3Min(point21, point22)),
        .upperBound = c.b3Max(c.b3Max(point11, point12), c.b3Max(point21, point22)),
    };
}

pub export fn b3GetHeightFieldTriangle(heightField: *const HeightField, triangleIndex: c_int) c.b3Triangle {
    base.assert(0 <= triangleIndex);
    base.assert(triangleIndex < 2 * (heightField.columnCount - 1) * (heightField.rowCount - 1));

    const columnCount = heightField.columnCount;
    const quadIndex = triangleIndex >> 1;
    const row = @divTrunc(quadIndex, columnCount - 1);
    const column = quadIndex - row * (columnCount - 1);

    const index11 = row * columnCount + column;
    const index12 = index11 + 1;
    const index21 = (row + 1) * columnCount + column;
    const index22 = index21 + 1;

    base.assert(c.b3GetHeightFieldMaterialIndices(heightField)[ix(quadIndex)] != hole);

    const corners = cellCorners(heightField, row, column);

    var triangle: c.b3Triangle = if ((triangleIndex & 1) == 0)
        .{ .vertices = .{ corners[0], corners[2], corners[1] }, .i1 = index11, .i2 = index21, .i3 = index12 }
    else
        .{ .vertices = .{ corners[3], corners[1], corners[2] }, .i1 = index22, .i2 = index12, .i3 = index21 };

    if (heightField.clockwise != 0) {
        std.mem.swap(Vec3, &triangle.vertices[1], &triangle.vertices[2]);
        std.mem.swap(c_int, &triangle.i2, &triangle.i3);
    }

    return triangle;
}

pub export fn b3GetHeightFieldMaterial(heightField: *const HeightField, triangleIndex: c_int) c_int {
    base.assert(0 <= triangleIndex);
    base.assert(triangleIndex < 2 * (heightField.columnCount - 1) * (heightField.rowCount - 1));

    const cellIndex = triangleIndex >> 1;
    return c.b3GetHeightFieldMaterialIndices(heightField)[ix(cellIndex)];
}

pub export fn b3GetHeightFieldNeighborNormal(heightField: *const HeightField, triangleIndex: c_int, edgeIndex: c_int, normal: *Vec3) bool {
    base.assert(0 <= triangleIndex and triangleIndex < c.b3GetHeightFieldTriangleCount(heightField));
    base.assert(0 <= edgeIndex and edgeIndex < 3);

    // Reflected
    const edge = if (heightField.clockwise != 0) 2 - edgeIndex else edgeIndex;

    const cellColumnCount = heightField.columnCount - 1;
    const cellRowCount = heightField.rowCount - 1;
    const cellIndex = triangleIndex >> 1;
    var row = @divTrunc(cellIndex, cellColumnCount);
    var column = cellIndex - row * cellColumnCount;
    const odd = (triangleIndex & 1) == 1;

    // Get the row and column for the neighbor cell.
    const step: c_int = if (odd) 1 else -1;
    if (edge == 0) {
        column += step;
    } else if (edge == 2) {
        row += step;
    }

    if (row < 0 or row >= cellRowCount or column < 0 or column >= cellColumnCount) {
        return false;
    }

    const neighborCell = row * cellColumnCount + column;

    if (c.b3GetHeightFieldMaterialIndices(heightField)[ix(neighborCell)] == hole) {
        return false;
    }

    const neighbor = b3GetHeightFieldTriangle(heightField, 2 * neighborCell + @as(c_int, if (odd) 0 else 1));
    const e1 = c.b3Sub(neighbor.vertices[1], neighbor.vertices[0]);
    const e2 = c.b3Sub(neighbor.vertices[2], neighbor.vertices[0]);
    normal.* = c.b3Normalize(c.b3Cross(e1, e2));
    return true;
}

pub export fn b3IsHeightFieldVertexConvex(heightField: *const HeightField, triangleIndex: c_int, vertexIndex: c_int) bool {
    base.assert(0 <= triangleIndex and triangleIndex < c.b3GetHeightFieldTriangleCount(heightField));
    base.assert(0 <= vertexIndex and vertexIndex < 3);

    if (heightField.vertexFlagOffset == 0) {
        return false;
    }

    const vertex = if (heightField.clockwise != 0) @rem(3 - vertexIndex, 3) else vertexIndex;

    const columnCount = heightField.columnCount;
    const cellIndex = triangleIndex >> 1;
    const row = @divTrunc(cellIndex, columnCount - 1);
    const column = cellIndex - row * (columnCount - 1);

    const offsets = [2][3]c_int{
        .{ 0, columnCount, 1 },
        .{ columnCount + 1, 1, columnCount },
    };

    const index = row * columnCount + column + offsets[ix(triangleIndex & 1)][ix(vertex)];
    const bytes: [*]const u8 = @ptrCast(heightField);
    const vertexBits = bytes + ix(heightField.vertexFlagOffset);
    return (vertexBits[ix(index >> 3)] & (@as(u8, 1) << @intCast(index & 7))) != 0;
}

pub export fn b3GetHeightFieldVertexTriangles(heightField: *const HeightField, vertex: c_int, triangles: *[6]c_int) c_int {
    const columnCount = heightField.columnCount;
    const cellColumnCount = columnCount - 1;
    const cellRowCount = heightField.rowCount - 1;
    const row = @divTrunc(vertex, columnCount);
    const column = vertex - row * columnCount;

    // The four cells around the vertex, and which of each cell's triangles touch it.
    const rowOffsets = [4]c_int{ 0, 0, -1, -1 };
    const columnOffsets = [4]c_int{ 0, -1, 0, -1 };
    const firstParity = [4]c_int{ 0, 0, 0, 1 };
    const lastParity = [4]c_int{ 0, 1, 1, 1 };

    const materialIndices = c.b3GetHeightFieldMaterialIndices(heightField);
    var count: usize = 0;
    for (0..4) |i| {
        const cellRow = row + rowOffsets[i];
        const cellColumn = column + columnOffsets[i];
        if (cellRow < 0 or cellRow >= cellRowCount or cellColumn < 0 or cellColumn >= cellColumnCount) {
            continue;
        }

        const cellIndex = cellRow * cellColumnCount + cellColumn;
        if (materialIndices[ix(cellIndex)] == hole) {
            continue;
        }

        var parity = firstParity[i];
        while (parity <= lastParity[i]) : (parity += 1) {
            triangles[count] = 2 * cellIndex + parity;
            count += 1;
        }
    }

    return @intCast(count);
}

pub export fn b3ComputeHeightFieldAABB(shape: *const HeightField, transform: c.b3Transform) AABB {
    return c.b3AABB_Transform(transform, shape.aabb);
}

pub export fn b3RayCastHeightField(heightField: *const HeightField, input: *const c.b3RayCastInput) c.b3CastOutput {
    const shapeCastInput: c.b3ShapeCastInput = .{
        .proxy = .{ .points = &input.origin, .count = 1, .radius = 0.0 },
        .translation = input.translation,
        .maxFraction = input.maxFraction,
    };

    return b3ShapeCastHeightField(heightField, &shapeCastInput);
}

/// The grid walk along one axis: the fraction per cell, the fraction of the first cell
/// boundary, and the cell step.
const GridStep = struct {
    deltaAlpha: f32,
    nextFraction: f32,
    delta: c_int,
};

// The ray can be slightly tilted yet remain within a single row or column once rasterized.
fn gridStep(start: c_int, end: c_int, scale: f32, clampedStart: f32, absClampedDelta: f32) GridStep {
    if (start < end) {
        base.assert(absClampedDelta > 0.0);

        // Going forward
        return .{
            .deltaAlpha = scale / absClampedDelta,
            .nextFraction = (scale * toFloat(start + 1) - clampedStart) / absClampedDelta,
            .delta = 1,
        };
    }

    if (end < start) {
        base.assert(absClampedDelta > 0.0);

        // Going backwards
        return .{
            .deltaAlpha = scale / absClampedDelta,
            .nextFraction = (clampedStart - scale * toFloat(start)) / absClampedDelta,
            .delta = -1,
        };
    }

    // Cast stays in a single column or row
    return .{ .deltaAlpha = 0.0, .nextFraction = flt_max, .delta = 0 };
}

fn rayHit(shapeStart: Vec3, shapeTranslation: Vec3, alpha: f32, normal: Vec3, triangleIndex: c_int, materialIndex: u8) c.b3CastOutput {
    return .{
        .point = c.b3MulAdd(shapeStart, alpha, shapeTranslation),
        .normal = c.b3Normalize(normal),
        .fraction = alpha,
        .triangleIndex = triangleIndex,
        .materialIndex = materialIndex,
        .hit = true,
    };
}

/// Shape cast against the triangle (origin, a, b), shifted to its first vertex.
fn castTriangle(pairInput: *c.b3ShapeCastPairInput, result: *c.b3CastOutput, bestFraction: *f32, shapeStart: Vec3, origin: Vec3, a: Vec3, b: Vec3, triangleIndex: c_int, materialIndex: u8) void {
    // shapeStart is the center of the proxy.
    const signedVolume = c.b3SignedVolume(origin, a, b, shapeStart);

    if (signedVolume >= 0.0) {
        // Shift origin to first vertex
        const triangleVertices = [3]Vec3{ c.b3Vec3_zero, c.b3Sub(a, origin), c.b3Sub(b, origin) };
        pairInput.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };
        pairInput.maxFraction = bestFraction.*;
        pairInput.transform.p = c.b3Neg(origin);

        const pairOutput = c.b3ShapeCast(pairInput);

        if (pairOutput.hit) {
            bestFraction.* = pairOutput.fraction;
            result.* = pairOutput;
            result.point = c.b3Add(result.point, origin);
            result.triangleIndex = triangleIndex;
            result.materialIndex = materialIndex;
        }
    }
}

// todo advance cast to the grid border immediately if it starts outside the row/column range
// todo terminate the cast immediately if it leaves the row/column range
pub export fn b3ShapeCastHeightField(heightField: *const HeightField, input: *const c.b3ShapeCastInput) c.b3CastOutput {
    const shapeBounds = c.b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
    const shapeTranslation = input.translation;
    const scale = heightField.scale;

    // The shape start is the center of the proxy.
    const shapeStart = c.b3AABB_Center(shapeBounds);
    const shapeDelta = c.b3MulSV(input.maxFraction, shapeTranslation);
    const shapeEnd = c.b3Add(shapeStart, shapeDelta);

    var result: c.b3CastOutput = .{};

    const shapeExtents = c.b3AABB_Extents(shapeBounds);
    const marginValue = maxAABBMargin();
    const margin: Vec3 = .{ .x = marginValue, .y = marginValue, .z = marginValue };
    const combinedBounds: AABB = .{
        .lowerBound = c.b3Sub(c.b3Sub(heightField.aabb.lowerBound, shapeExtents), margin),
        .upperBound = c.b3Add(c.b3Add(heightField.aabb.upperBound, shapeExtents), margin),
    };

    var minFraction: f32 = undefined;
    var maxFraction: f32 = undefined;
    const intersects = c.b3RayCastAABB(combinedBounds, shapeStart, shapeEnd, &minFraction, &maxFraction);
    if (!intersects) {
        return result;
    }

    // These are for walking the grid, not the triangle cast.
    // The triangle cast uses the unclamped ray and fraction.
    var clampedStart = c.b3MulAdd(shapeStart, minFraction, shapeDelta);
    const clampedDelta = c.b3MulSV(maxFraction - minFraction, shapeDelta);

    // Preserve the un-shifted center sweep. clampedStart/clampedEnd get pushed out to the
    // leading box corner below to drive the grid DDA, but the swept-volume AABB used to
    // cull cells must stay centered on the actual shape path.
    const centerStart = clampedStart;
    const centerEnd = c.b3Add(clampedStart, clampedDelta);

    // The grid traversal starts from the leading shape bounds corner
    var signX: f32 = 1.0;
    if (shapeTranslation.x >= 0.0) {
        clampedStart.x += shapeExtents.x;
    } else {
        clampedStart.x -= shapeExtents.x;
        signX = -1.0;
    }

    var signZ: f32 = 1.0;
    if (shapeTranslation.z >= 0.0) {
        clampedStart.z += shapeExtents.z;
    } else {
        clampedStart.z -= shapeExtents.z;
        signZ = -1.0;
    }

    // Shift the end as well
    const clampedEnd = c.b3Add(clampedStart, clampedDelta);

    // Row and column range for the shape cast
    const columnStart = floorInt(clampedStart.x / scale.x);
    const columnEnd = floorInt(clampedEnd.x / scale.x);
    const rowStart = floorInt(clampedStart.z / scale.z);
    const rowEnd = floorInt(clampedEnd.z / scale.z);

    const absClampedDelta = c.b3Abs(clampedDelta);

    // Precompute increments for row and column traversal.
    const stepX = gridStep(columnStart, columnEnd, scale.x, clampedStart.x, absClampedDelta.x);
    const stepZ = gridStep(rowStart, rowEnd, scale.z, clampedStart.z, absClampedDelta.z);
    var nextFractionX = stepX.nextFraction;
    var nextFractionZ = stepZ.nextFraction;

    // Column and row range for 2D projected initial shape bounds
    var boxColumnHead = columnStart;
    var boxRowHead = rowStart;

    var boxColumnTail = floorInt((clampedStart.x - 2.0 * signX * shapeExtents.x) / scale.x);
    var boxRowTail = floorInt((clampedStart.z - 2.0 * signZ * shapeExtents.z) / scale.z);

    var bestFraction = input.maxFraction;

    // nextFractionX / nextFractionZ advance in units of the clamped sweep
    // [minFraction, maxFraction], but bestFraction is a fraction of the full input
    // translation. Precompute the affine map from clamped space to input space so
    // the loop termination test compares like with like. Otherwise it can exit
    // early and miss a closer hit in a later cell.
    const gridFractionScale = input.maxFraction * (maxFraction - minFraction);
    const gridFractionOffset = input.maxFraction * minFraction;

    const rowCount = heightField.rowCount;
    const columnCount = heightField.columnCount;
    const materialIndices = c.b3GetHeightFieldMaterialIndices(heightField);

    var pairInput: c.b3ShapeCastPairInput = .{
        .proxyB = input.proxy,
        .transform = c.b3Transform_identity,
        .translationB = input.translation,
        .canEncroach = input.canEncroach,
    };

    const castBounds: AABB = .{
        .lowerBound = c.b3Sub(c.b3Min(centerStart, centerEnd), shapeExtents),
        .upperBound = c.b3Add(c.b3Max(centerStart, centerEnd), shapeExtents),
    };

    // The ray origin is the center of the shape.
    const rayOrigin = loadV(shapeStart);
    const rayTranslation = loadV(shapeTranslation);

    const clockwise = heightField.clockwise != 0;
    const isRay = input.proxy.count == 1 and input.proxy.radius == 0.0;

    while (true) {
        const column1 = @min(boxColumnTail, boxColumnHead);
        const column2 = @max(boxColumnTail, boxColumnHead);
        const row1 = @min(boxRowTail, boxRowHead);
        const row2 = @max(boxRowTail, boxRowHead);

        var row = row1;
        while (row <= row2) : (row += 1) {
            if (row < 0 or rowCount - 1 <= row) {
                continue;
            }

            var column = column1;
            while (column <= column2) : (column += 1) {
                if (column < 0 or columnCount - 1 <= column) {
                    continue;
                }

                const cellIndex = row * (columnCount - 1) + column;
                base.assert(cellIndex < (rowCount - 1) * (columnCount - 1));

                const materialIndex = materialIndices[ix(cellIndex)];
                if (materialIndex == hole) {
                    continue;
                }

                const corners = cellCorners(heightField, row, column);
                const point11 = corners[0];
                var point12 = corners[1];
                var point21 = corners[2];
                const point22 = corners[3];

                if (clockwise) {
                    std.mem.swap(Vec3, &point12, &point21);
                }

                // I know the min/max x and z values, but not the min/max heights.
                const bounds = cellBounds(point11, point12, point21, point22);
                if (!c.b3AABB_Overlaps(castBounds, bounds)) {
                    continue;
                }

                const triangleIndex1 = 2 * cellIndex;
                const triangleIndex2 = triangleIndex1 + 1;

                if (isRay) {
                    // Ray cast
                    var alpha = intersectRayTriangle(rayOrigin, rayTranslation, loadV(point11), loadV(point21), loadV(point12));
                    base.assert(0 <= alpha and alpha <= 1.0);

                    if (alpha < bestFraction) {
                        const normal = c.b3Cross(c.b3Sub(point21, point11), c.b3Sub(point12, point11));
                        result = rayHit(shapeStart, shapeTranslation, alpha, normal, triangleIndex1, materialIndex);
                        bestFraction = alpha;
                    }

                    alpha = intersectRayTriangle(rayOrigin, rayTranslation, loadV(point22), loadV(point12), loadV(point21));
                    base.assert(0 <= alpha and alpha <= 1.0);

                    if (alpha < bestFraction) {
                        const normal = c.b3Cross(c.b3Sub(point22, point21), c.b3Sub(point12, point21));
                        result = rayHit(shapeStart, shapeTranslation, alpha, normal, triangleIndex2, materialIndex);
                        bestFraction = alpha;
                    }
                } else {
                    // Shape cast
                    castTriangle(&pairInput, &result, &bestFraction, shapeStart, point11, point21, point12, triangleIndex1, materialIndex);
                    castTriangle(&pairInput, &result, &bestFraction, shapeStart, point21, point22, point12, triangleIndex2, materialIndex);
                }
            }
        }

        // These fractions always increase to guarantee the loop eventually exits.
        // Map them from clamped-sweep space into input-translation space before
        // comparing against bestFraction.
        const inputFractionX = if (nextFractionX == flt_max) flt_max else gridFractionOffset + nextFractionX * gridFractionScale;
        const inputFractionZ = if (nextFractionZ == flt_max) flt_max else gridFractionOffset + nextFractionZ * gridFractionScale;
        if (inputFractionX > bestFraction and inputFractionZ > bestFraction) {
            break;
        }

        // Advance the cast to the next column or row
        if (nextFractionX <= nextFractionZ) {
            if (boxColumnHead == columnEnd) {
                // Hit the end already
                break;
            }

            // Advance to next column
            boxColumnHead += stepX.delta;

            // Build a single column to cast
            boxColumnTail = boxColumnHead;

            if (shapeExtents.z == 0.0) {
                // Single row
                boxRowTail = boxRowHead;
            } else {
                // Rasterize shape row
                const rowIntercept = clampedStart.z + nextFractionX * clampedDelta.z;
                boxRowTail = floorInt((rowIntercept - 2.0 * signZ * shapeExtents.z) / scale.z);
            }

            nextFractionX += stepX.deltaAlpha;
        } else {
            if (boxRowHead == rowEnd) {
                // Hit the end already
                break;
            }

            // Advance to next row
            boxRowHead += stepZ.delta;

            // Build a single row to cast
            boxRowTail = boxRowHead;

            if (shapeExtents.x == 0.0) {
                // Single column
                boxColumnTail = boxColumnHead;
            } else {
                // Rasterize shape column
                const columnIntercept = clampedStart.x + nextFractionZ * clampedDelta.x;
                boxColumnTail = floorInt((columnIntercept - 2.0 * signX * shapeExtents.x) / scale.x);
            }

            nextFractionZ += stepZ.deltaAlpha;
        }
    }

    return result;
}

/// Distance from the query proxy (input.proxyB) to one triangle within the overlap tolerance.
fn overlapsTriangle(input: *c.b3DistanceInput, cache: *c.b3SimplexCache, triangleVertices: [3]Vec3) bool {
    input.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };

    // reset the cache
    cache.count = 0;

    // get distance between triangle and query shape
    const output = c.b3ShapeDistance(input, cache, null, 0);

    const tolerance = 0.1 * linearSlop();
    return output.distance < tolerance;
}

pub export fn b3OverlapHeightField(shape: *const HeightField, shapeTransform: c.b3Transform, proxy: *const c.b3ShapeProxy) bool {
    var buffer = uninit([c.B3_MAX_SHAPE_CAST_POINTS]Vec3);
    const localProxy = c.b3MakeLocalProxy(proxy, shapeTransform, &buffer);
    const aabb = c.b3ComputeProxyAABB(&localProxy);

    const scale = shape.scale;
    const minRow = floorInt(aabb.lowerBound.z / scale.z);
    const maxRow = floorInt(aabb.upperBound.z / scale.z);
    const minCol = floorInt(aabb.lowerBound.x / scale.x);
    const maxCol = floorInt(aabb.upperBound.x / scale.x);

    const boundsMin = loadV(aabb.lowerBound);
    const boundsMax = loadV(aabb.upperBound);
    const boundsCenter = @as(V4, @splat(0.5)) * (boundsMin + boundsMax);
    const boundsExtent = boundsMax - boundsCenter;

    var input: c.b3DistanceInput = .{
        .proxyB = localProxy,
        .transform = c.b3Transform_identity,
        .useRadii = true,
    };

    var cache: c.b3SimplexCache = .{};

    const materialIndices = c.b3GetHeightFieldMaterialIndices(shape);

    // Outer loop on rows and inner loop on columns so that triangle indices increase monotonically.
    var row = minRow;
    while (row <= maxRow) : (row += 1) {
        if (row < 0 or shape.rowCount - 1 <= row) {
            continue;
        }

        var column = minCol;
        while (column <= maxCol) : (column += 1) {
            if (column < 0 or shape.columnCount - 1 <= column) {
                continue;
            }

            const cellIndex = row * (shape.columnCount - 1) + column;
            base.assert(cellIndex < (shape.rowCount - 1) * (shape.columnCount - 1));
            if (materialIndices[ix(cellIndex)] == hole) {
                continue;
            }

            const corners = cellCorners(shape, row, column);
            const point11 = corners[0];
            const point12 = corners[1];
            const point21 = corners[2];
            const point22 = corners[3];

            const v11 = loadV(point11);
            const v12 = loadV(point12);
            const v21 = loadV(point21);
            const v22 = loadV(point22);

            if (testBoundsTriangleOverlap(boundsCenter, boundsExtent, v11, v21, v12)) {
                if (overlapsTriangle(&input, &cache, .{ point11, point21, point12 })) {
                    // overlap detected
                    return true;
                }
            }

            if (testBoundsTriangleOverlap(boundsCenter, boundsExtent, v21, v22, v12)) {
                if (overlapsTriangle(&input, &cache, .{ point22, point12, point21 })) {
                    // overlap detected
                    return true;
                }
            }
        }
    }

    return false;
}

pub export fn b3QueryHeightField(heightField: *const HeightField, bounds: AABB, fcn: *const c.b3MeshQueryFcn, context: ?*anyopaque) void {
    const scale = heightField.scale;

    const minRow = floorInt(bounds.lowerBound.z / scale.z);
    const maxRow = floorInt(bounds.upperBound.z / scale.z);
    const minCol = floorInt(bounds.lowerBound.x / scale.x);
    const maxCol = floorInt(bounds.upperBound.x / scale.x);

    const materialIndices = c.b3GetHeightFieldMaterialIndices(heightField);
    const clockwise = heightField.clockwise != 0;

    // Outer loop on rows and inner loop on columns so that triangle indices
    // increase monotonically.
    var row = minRow;
    while (row <= maxRow) : (row += 1) {
        if (row < 0 or heightField.rowCount - 1 <= row) {
            continue;
        }

        var column = minCol;
        while (column <= maxCol) : (column += 1) {
            if (column < 0 or heightField.columnCount - 1 <= column) {
                continue;
            }

            const cellIndex = row * (heightField.columnCount - 1) + column;
            base.assert(cellIndex < (heightField.rowCount - 1) * (heightField.columnCount - 1));
            if (materialIndices[ix(cellIndex)] == hole) {
                continue;
            }

            const corners = cellCorners(heightField, row, column);
            const point11 = corners[0];
            const point12 = corners[1];
            const point21 = corners[2];
            const point22 = corners[3];

            // I know the min/max x and z values, but not the min/max heights.
            // This could be done with no branching in SIMD.
            const cellBound = cellBounds(point11, point12, point21, point22);

            if (c.b3AABB_Overlaps(bounds, cellBound)) {
                const triangleIndex = 2 * cellIndex;

                if (clockwise) {
                    _ = fcn(point11, point12, point21, triangleIndex, context);
                    _ = fcn(point22, point21, point12, triangleIndex + 1, context);
                } else {
                    _ = fcn(point11, point21, point12, triangleIndex, context);
                    _ = fcn(point22, point12, point21, triangleIndex + 1, context);
                }
            }
        }
    }
}

/// The mover's distance to one front-facing triangle, when it is within the mover radius and
/// not a deep overlap.
fn moverTriangle(input: *c.b3DistanceInput, cache: *c.b3SimplexCache, mover: *const c.b3Capsule, center: Vec3, triangleVertices: [3]Vec3) ?c.b3DistanceOutput {
    const signedVolume = c.b3SignedVolume(triangleVertices[0], triangleVertices[1], triangleVertices[2], center);

    // Front side?
    if (signedVolume >= 0.0) {
        input.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };

        // reset the cache
        cache.count = 0;

        // get distance between triangle and mover
        const output = c.b3ShapeDistance(input, cache, null, 0);

        // Zero distance is a deep overlap.
        if (output.distance != 0.0 and output.distance <= mover.radius) {
            return output;
        }
    }

    return null;
}

pub export fn b3CollideMoverAndHeightField(planes: [*]c.b3PlaneResult, capacity: c_int, shape: *const HeightField, mover: *const c.b3Capsule) c_int {
    var distanceInput: c.b3DistanceInput = .{
        .proxyB = .{ .points = &mover.center1, .count = 2, .radius = 0.0 },
        .transform = c.b3Transform_identity,
        .useRadii = false,
    };

    var cache: c.b3SimplexCache = .{};

    const radius = mover.radius;
    const center = c.b3Lerp(mover.center1, mover.center2, 0.5);
    const center1 = loadV(mover.center1);
    const center2 = loadV(mover.center2);
    const r: V4 = @splat(radius);
    const boundsMin = minV(center1, center2) - r;
    const boundsMax = maxV(center1, center2) + r;
    const boundsCenter = @as(V4, @splat(0.5)) * (boundsMin + boundsMax);
    const boundsExtent = boundsMax - boundsCenter;

    const localMinX = boundsMin[0];
    const localMinZ = boundsMin[2];
    const localMaxX = boundsMax[0];
    const localMaxZ = boundsMax[2];

    const scale = shape.scale;
    const minRow = floorInt(localMinZ / scale.z);
    const maxRow = floorInt(localMaxZ / scale.z);
    const minCol = floorInt(localMinX / scale.x);
    const maxCol = floorInt(localMaxX / scale.x);

    const clockWise = shape.clockwise != 0;
    const materialIndices = c.b3GetHeightFieldMaterialIndices(shape);

    var planeCount: c_int = 0;

    // Outer loop on rows and inner loop on columns so that triangle indices
    // increase monotonically.
    var row = minRow;
    while (row <= maxRow) : (row += 1) {
        if (row < 0 or shape.rowCount - 1 <= row) {
            continue;
        }

        var column = minCol;
        while (column <= maxCol) : (column += 1) {
            if (column < 0 or shape.columnCount - 1 <= column) {
                continue;
            }

            const cellIndex = row * (shape.columnCount - 1) + column;
            base.assert(cellIndex < (shape.rowCount - 1) * (shape.columnCount - 1));
            const material = materialIndices[ix(cellIndex)];
            if (material == hole) {
                continue;
            }

            const corners = cellCorners(shape, row, column);
            const point11 = corners[0];
            var point12 = corners[1];
            var point21 = corners[2];
            const point22 = corners[3];

            if (clockWise) {
                std.mem.swap(Vec3, &point12, &point21);
            }

            const v11 = loadV(point11);
            const v12 = loadV(point12);
            const v21 = loadV(point21);
            const v22 = loadV(point22);

            if (testBoundsTriangleOverlap(boundsCenter, boundsExtent, v11, v21, v12)) {
                if (moverTriangle(&distanceInput, &cache, mover, center, .{ point11, point21, point12 })) |output| {
                    planes[ix(planeCount)] = .{
                        .plane = .{ .normal = output.normal, .offset = mover.radius - output.distance },
                        .point = output.pointA,
                        .triangleIndex = 2 * cellIndex,
                        .childIndex = 0,
                        .materialIndex = material,
                    };
                    planeCount += 1;

                    if (planeCount == capacity) {
                        return planeCount;
                    }
                }
            }

            if (testBoundsTriangleOverlap(boundsCenter, boundsExtent, v21, v22, v12)) {
                if (moverTriangle(&distanceInput, &cache, mover, center, .{ point22, point12, point21 })) |output| {
                    planes[ix(planeCount)] = .{
                        .plane = .{ .normal = output.normal, .offset = mover.radius - output.distance },
                        .point = output.pointA,
                        .triangleIndex = 2 * cellIndex + 1,
                        .childIndex = 0,
                        .materialIndex = material,
                    };
                    planeCount += 1;

                    if (planeCount == capacity) {
                        return planeCount;
                    }
                }
            }
        }
    }

    return planeCount;
}

/// b3CreateGrid's and b3CreateWave's shared tail: every 16th cell a hole if asked, then the
/// field. Frees `heights`.
fn createFromHeights(heights: [*c]f32, rowCount: c_int, columnCount: c_int, scale: Vec3, makeHoles: bool) *HeightField {
    const heightCount = rowCount * columnCount;
    const cellCount = (rowCount - 1) * (columnCount - 1);
    const materialIndices = alloc(u8, cellCount);

    var i: c_int = 0;
    while (i < rowCount - 1) : (i += 1) {
        var j: c_int = 0;
        while (j < columnCount - 1) : (j += 1) {
            const k = i * (columnCount - 1) + j;
            materialIndices[ix(k)] = if (makeHoles and k > 0 and @rem(k, 16) == 0) hole else 0;
        }
    }

    const data: c.b3HeightFieldDef = .{
        .heights = heights,
        .materialIndices = materialIndices,
        .scale = scale,
        .countX = columnCount,
        .countZ = rowCount,
        .globalMinimumHeight = -256.0,
        .globalMaximumHeight = 256.0,
        .clockwiseWinding = false,
    };

    const heightField = b3CreateHeightField(&data);

    free(f32, heights, heightCount);
    free(u8, materialIndices, cellCount);

    return heightField;
}

pub export fn b3CreateGrid(rowCount: c_int, columnCount: c_int, scale: Vec3, makeHoles: bool) *HeightField {
    const heightCount = rowCount * columnCount;
    const heights = alloc(f32, heightCount);

    for (0..ix(heightCount)) |k| {
        heights[k] = 0.0;
    }

    return createFromHeights(heights, rowCount, columnCount, scale, makeHoles);
}

pub export fn b3CreateWave(rowCount: c_int, columnCount: c_int, scale: Vec3, rowFrequency: f32, columnFrequency: f32, makeHoles: bool) *HeightField {
    const heights = alloc(f32, rowCount * columnCount);

    const omegaZ = 2.0 * c.B3_PI * rowFrequency;
    const omegaX = 2.0 * c.B3_PI * columnFrequency;

    var i: c_int = 0;
    while (i < rowCount) : (i += 1) {
        const rowHeight = c.b3ComputeCosSin(omegaZ * toFloat(i)).sine;

        var j: c_int = 0;
        while (j < columnCount) : (j += 1) {
            const k = i * columnCount + j;
            const columnHeight = c.b3ComputeCosSin(omegaX * toFloat(j)).sine;
            heights[ix(k)] = rowHeight * columnHeight;
        }
    }

    return createFromHeights(heights, rowCount, columnCount, scale, makeHoles);
}

pub export fn b3DestroyHeightField(heightField: *HeightField) void {
    c.b3Free(heightField, ix(heightField.byteCount));
}

pub export fn b3DumpHeightData(data: *const c.b3HeightFieldDef, fileName: [*:0]const u8) void {
    const file = c.fopen(fileName, "w");
    if (file == null) {
        return;
    }

    // C varargs: floats travel as double, bool and uint8_t as int.
    _ = c.fprintf(file, "%d %d\n", data.countX, data.countZ);
    _ = c.fprintf(file, "%.9f %.9f %.9f\n", @as(f64, data.scale.x), @as(f64, data.scale.y), @as(f64, data.scale.z));
    _ = c.fprintf(file, "%.9f %.9f\n", @as(f64, data.globalMinimumHeight), @as(f64, data.globalMaximumHeight));
    _ = c.fprintf(file, "%d\n", @as(c_int, @intFromBool(data.clockwiseWinding)));

    const heightCount = data.countX * data.countZ;
    for (0..ix(heightCount)) |i| {
        _ = c.fprintf(file, "%.9f\n", @as(f64, data.heights[i]));
    }

    const materialCount = (data.countX - 1) * (data.countZ - 1);
    for (0..ix(materialCount)) |i| {
        _ = c.fprintf(file, "%d\n", @as(c_int, data.materialIndices[i]));
    }

    _ = c.fclose(file);
}

/// b3LoadHeightField's reader. On a short or malformed file it frees what it allocated and
/// returns false.
fn readHeightData(file: File, data: *c.b3HeightFieldDef) bool {
    // Read dimensions
    if (c.fscanf(file, "%d %d", &data.countX, &data.countZ) != 2) {
        return false;
    }

    // Read scale
    if (c.fscanf(file, "%f %f %f", &data.scale.x, &data.scale.y, &data.scale.z) != 3) {
        return false;
    }

    // Read global height bounds
    if (c.fscanf(file, "%f %f", &data.globalMinimumHeight, &data.globalMaximumHeight) != 2) {
        return false;
    }

    // Read clockwise winding
    var clockwise: c_int = 0;
    if (c.fscanf(file, "%d", &clockwise) != 1) {
        return false;
    }
    data.clockwiseWinding = clockwise != 0;

    // Allocate and read height data
    const heightCount = data.countX * data.countZ;
    data.heights = alloc(f32, heightCount);

    for (0..ix(heightCount)) |i| {
        if (c.fscanf(file, "%f", data.heights + i) != 1) {
            free(f32, data.heights, heightCount);
            return false;
        }
    }

    // Allocate and read material indices
    const materialCount = (data.countX - 1) * (data.countZ - 1);
    data.materialIndices = alloc(u8, materialCount);

    for (0..ix(materialCount)) |i| {
        var materialIndex: c_int = 0;
        if (c.fscanf(file, "%d", &materialIndex) != 1) {
            free(f32, data.heights, heightCount);
            free(u8, data.materialIndices, materialCount);
            return false;
        }
        data.materialIndices[i] = @truncate(@as(c_uint, @bitCast(materialIndex)));
    }

    return true;
}

pub export fn b3LoadHeightField(fileName: [*:0]const u8) ?*HeightField {
    const file = c.fopen(fileName, "r");
    if (file == null) {
        return null;
    }

    var data: c.b3HeightFieldDef = .{};
    const ok = readHeightData(file, &data);
    _ = c.fclose(file);
    if (!ok) {
        return null;
    }

    // Create height field from loaded data
    const heightField = b3CreateHeightField(&data);

    // Clean up temporary allocations
    free(f32, data.heights, data.countX * data.countZ);
    free(u8, data.materialIndices, (data.countX - 1) * (data.countZ - 1));

    return heightField;
}
