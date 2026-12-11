///|
/// Blackbox tests for the PlyKit public API. Run with `moon test`.

///|
fn expect_ok(
  result : Result[@plykit.PointCloud, String],
) -> @plykit.PointCloud raise {
  match result {
    Ok(cloud) => cloud
    Err(message) => {
      println("unexpected parse error: \{message}")
      assert_true(false)
      { points: [], labels: [], }
    }
  }
}

///|
fn expect_err(result : Result[@plykit.PointCloud, String]) -> String raise {
  match result {
    Ok(_) => {
      println("expected an error, but parsing succeeded")
      assert_true(false)
      ""
    }
    Err(message) => message
  }
}

///|
test "parse a plain ASCII PLY" {
  let input1 =
    #|ply
    #|format ascii 1.0
    #|element vertex 3
    #|property float x
    #|property float y
    #|property float z
    #|end_header
    #|0 0 0
    #|1.5 -2 0.25
    #|3 4 5
    #|
  let cloud = expect_ok(@plykit.parse_ascii_ply(input1))
  assert_eq(cloud.points.length(), 3)
  assert_true(cloud.points[0] == @plykit.Point::new(0.0, 0.0, 0.0))
  assert_true(cloud.points[1] == @plykit.Point::new(1.5, -2.0, 0.25))
  assert_true(cloud.points[2] == @plykit.Point::new(3.0, 4.0, 5.0))
}

///|
test "extra property columns are located by header order" {
  // Heritage scans often carry color, normal and semantic-label columns,
  // and x/y/z are not necessarily the first three columns.
  let input2 =
    #|ply
    #|format ascii 1.0
    #|comment scanned timber joint
    #|element vertex 2
    #|property float scalar_field
    #|property float x
    #|property uchar red
    #|property float y
    #|property uchar green
    #|property float z
    #|property uchar blue
    #|property float nx
    #|property float ny
    #|property float nz
    #|end_header
    #|7 1.0 255 2.0 128 3.0 0 0 0 1
    #|8 -1.0 0 0.5 64 2.5 255 0 1 0
    #|
  let cloud = expect_ok(@plykit.parse_ascii_ply(input2))
  assert_eq(cloud.points.length(), 2)
  assert_true(cloud.points[0] == @plykit.Point::new(1.0, 2.0, 3.0))
  assert_true(cloud.points[1] == @plykit.Point::new(-1.0, 0.5, 2.5))
}

///|
test "elements after vertex have their rows ignored" {
  let input3 =
    #|ply
    #|format ascii 1.0
    #|element vertex 2
    #|property float x
    #|property float y
    #|property float z
    #|element face 1
    #|property list uchar int vertex_indices
    #|end_header
    #|0 0 0
    #|1 1 1
    #|3 0 1 0
    #|
  let cloud = expect_ok(@plykit.parse_ascii_ply(input3))
  assert_eq(cloud.points.length(), 2)
}

///|
test "stats reports count, bounding box and centroid" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(-1.0, 2.0, 0.0),
      @plykit.Point::new(3.0, -2.0, 4.0),
      @plykit.Point::new(1.0, 0.0, 2.0),
    ],
    labels: [],
  }
  match cloud.stats() {
    Some(stats) => {
      assert_eq(stats.count, 3)
      assert_true(stats.min == @plykit.Point::new(-1.0, -2.0, 0.0))
      assert_true(stats.max == @plykit.Point::new(3.0, 2.0, 4.0))
      assert_true(stats.centroid == @plykit.Point::new(1.0, 0.0, 2.0))
    }
    None => assert_true(false)
  }
}

///|
test "stats of an empty cloud is None" {
  let cloud : @plykit.PointCloud = { points: [], labels: [], }
  assert_true(cloud.stats() is None)
}

///|
test "voxel downsample merges points inside one voxel" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(0.0, 0.0, 0.0),
      @plykit.Point::new(0.5, 0.5, 0.5),
      @plykit.Point::new(2.0, 0.0, 0.0),
      @plykit.Point::new(-0.5, 0.0, 0.0),
    ],
    labels: [],
  }
  let downsampled = expect_ok(cloud.voxel_downsample(1.0))
  assert_eq(downsampled.points.length(), 3)
  // First voxel keeps the centroid of its two points.
  assert_true(downsampled.points[0] == @plykit.Point::new(0.25, 0.25, 0.25))
  assert_true(downsampled.points[1] == @plykit.Point::new(2.0, 0.0, 0.0))
  // Negative coordinates fall into their own voxel (floor, not truncation).
  assert_true(downsampled.points[2] == @plykit.Point::new(-0.5, 0.0, 0.0))
}

///|
test "voxel downsample rejects a non-positive voxel size" {
  let cloud : @plykit.PointCloud = {
    points: [@plykit.Point::new(0.0, 0.0, 0.0)],
    labels: [],
  }
  let _ = expect_err(cloud.voxel_downsample(0.0))
  let _ = expect_err(cloud.voxel_downsample(-1.0))
}

///|
test "ASCII PLY output round-trips through the parser" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(0.5, -1.25, 3.0),
      @plykit.Point::new(10.0, 20.0, 30.0),
    ],
    labels: [],
  }
  let reparsed = expect_ok(@plykit.parse_ascii_ply(cloud.to_ascii_ply()))
  assert_true(reparsed == cloud)
}

///|
test "invalid inputs produce errors instead of panicking" {
  // Missing magic line.
  let _ = expect_err(@plykit.parse_ascii_ply("not a ply file"))
  // Binary PLY is out of MVP scope and must be rejected explicitly.
  let input4 =
    #|ply
    #|format binary_little_endian 1.0
    #|element vertex 0
    #|property float x
    #|property float y
    #|property float z
    #|end_header
    #|
  let _ = expect_err(@plykit.parse_ascii_ply(input4))
  // Missing z property.
  let input5 =
    #|ply
    #|format ascii 1.0
    #|element vertex 1
    #|property float x
    #|property float y
    #|end_header
    #|0 0
    #|
  let _ = expect_err(@plykit.parse_ascii_ply(input5))
  // Fewer vertex rows than declared.
  let input6 =
    #|ply
    #|format ascii 1.0
    #|element vertex 2
    #|property float x
    #|property float y
    #|property float z
    #|end_header
    #|0 0 0
    #|
  let _ = expect_err(@plykit.parse_ascii_ply(input6))
  // Non-numeric coordinate.
  let input7 =
    #|ply
    #|format ascii 1.0
    #|element vertex 1
    #|property float x
    #|property float y
    #|property float z
    #|end_header
    #|0 abc 0
    #|
  let _ = expect_err(@plykit.parse_ascii_ply(input7))
  // Row with too few columns.
  let input8 =
    #|ply
    #|format ascii 1.0
    #|element vertex 1
    #|property float x
    #|property float y
    #|property float z
    #|property uchar red
    #|end_header
    #|0 0 0
    #|
  let _ = expect_err(@plykit.parse_ascii_ply(input8))
}

///|
test "parse_xyz accepts space and comma separators, skips comments" {
  let input =
    #|# heritage scan export
    #|0 0 0
    #|
    #|1.5, -2, 0.25
    #|3,4,5
    #|
  let cloud = expect_ok(@plykit.parse_xyz(input))
  assert_eq(cloud.points.length(), 3)
  assert_true(cloud.points[1] == @plykit.Point::new(1.5, -2.0, 0.25))
  assert_true(cloud.points[2] == @plykit.Point::new(3.0, 4.0, 5.0))
}

///|
test "parse_xyz ignores extra columns after xyz" {
  // Heritage txt exports carry R G B label Nx Ny Nz after the coordinates.
  let cloud = expect_ok(
    @plykit.parse_xyz("1 2 3 255 128 0 7 0 0 1\n-1 0.5 2.5 0 64 255 8 0 1 0\n"),
  )
  assert_eq(cloud.points.length(), 2)
  assert_true(cloud.points[0] == @plykit.Point::new(1.0, 2.0, 3.0))
  assert_true(cloud.points[1] == @plykit.Point::new(-1.0, 0.5, 2.5))
}

///|
test "parse_xyz reports bad lines and accepts empty input" {
  let _ = expect_err(@plykit.parse_xyz("1 2\n"))
  let _ = expect_err(@plykit.parse_xyz("0 0 0\n1 abc 3\n"))
  let empty = expect_ok(@plykit.parse_xyz("# only a comment\n\n"))
  assert_eq(empty.points.length(), 0)
}

///|
test "merge concatenates clouds in order without mutating inputs" {
  let a : @plykit.PointCloud = {
    points: [@plykit.Point::new(0.0, 0.0, 0.0)],
    labels: [],
  }
  let b : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(1.0, 1.0, 1.0),
      @plykit.Point::new(2.0, 2.0, 2.0),
    ],
    labels: [],
  }
  let merged = a.merge(b)
  assert_eq(merged.points.length(), 3)
  assert_true(merged.points[0] == @plykit.Point::new(0.0, 0.0, 0.0))
  assert_true(merged.points[2] == @plykit.Point::new(2.0, 2.0, 2.0))
  assert_eq(a.points.length(), 1)
  let empty : @plykit.PointCloud = { points: [], labels: [], }
  assert_eq(empty.merge(empty).points.length(), 0)
}

///|
test "translate shifts every point" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(1.0, 2.0, 3.0),
      @plykit.Point::new(-1.0, 0.0, 0.5),
    ],
    labels: [],
  }
  let moved = cloud.translate(10.0, -2.0, 0.5)
  assert_true(moved.points[0] == @plykit.Point::new(11.0, 0.0, 3.5))
  assert_true(moved.points[1] == @plykit.Point::new(9.0, -2.0, 1.0))
  // Original cloud is unchanged.
  assert_true(cloud.points[0] == @plykit.Point::new(1.0, 2.0, 3.0))
}

///|
test "scale converts units and rejects a zero factor" {
  let cloud : @plykit.PointCloud = {
    points: [@plykit.Point::new(1500.0, -250.0, 0.0)],
    labels: [],
  }
  let metres = expect_ok(cloud.scale(0.001))
  assert_true(metres.points[0] == @plykit.Point::new(1.5, -0.25, 0.0))
  let _ = expect_err(cloud.scale(0.0))
}

///|
test "stats center and size describe the bounding box" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(-1.0, 2.0, 0.0),
      @plykit.Point::new(3.0, -2.0, 4.0),
    ],
    labels: [],
  }
  match cloud.stats() {
    Some(stats) => {
      assert_true(stats.center() == @plykit.Point::new(1.0, 0.0, 2.0))
      assert_true(stats.size() == @plykit.Point::new(4.0, 4.0, 4.0))
    }
    None => assert_true(false)
  }
}

///|
test "crop_to_box keeps inside and boundary points only" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(0.0, 0.0, 0.0),
      @plykit.Point::new(1.0, 1.0, 1.0),
      @plykit.Point::new(2.0, 0.0, 0.0),
      @plykit.Point::new(0.5, 0.5, 5.0),
    ],
    labels: [],
  }
  let cropped = expect_ok(
    cloud.crop_to_box(
      @plykit.Point::new(0.0, 0.0, 0.0),
      @plykit.Point::new(1.0, 1.0, 1.0),
    ),
  )
  assert_eq(cropped.points.length(), 2)
  assert_true(cropped.points[1] == @plykit.Point::new(1.0, 1.0, 1.0))
}

///|
test "crop_to_box rejects an inverted box" {
  let cloud : @plykit.PointCloud = {
    points: [@plykit.Point::new(0.0, 0.0, 0.0)],
    labels: [],
  }
  let _ = expect_err(
    cloud.crop_to_box(
      @plykit.Point::new(1.0, 0.0, 0.0),
      @plykit.Point::new(0.0, 1.0, 1.0),
    ),
  )
}

///|
fn numbered_cloud(n : Int32) -> @plykit.PointCloud {
  let points : Array[@plykit.Point] = []
  for i = 0; i < n; i = i + 1 {
    points.push(@plykit.Point::new(i.to_double(), 0.0, 0.0))
  }
  { points, labels: [], }
}

///|
test "random_downsample is reproducible for a given seed" {
  let cloud = numbered_cloud(20)
  let first = expect_ok(cloud.random_downsample(5, 42))
  let second = expect_ok(cloud.random_downsample(5, 42))
  assert_eq(first.points.length(), 5)
  assert_true(first == second)
  // Selected points keep their original relative order (x ascending here).
  for i = 1; i < first.points.length(); i = i + 1 {
    assert_true(first.points[i].x > first.points[i - 1].x)
  }
}

///|
test "random_downsample with another seed selects differently" {
  let cloud = numbered_cloud(20)
  let a = expect_ok(cloud.random_downsample(5, 42))
  let b = expect_ok(cloud.random_downsample(5, 7))
  assert_true(a != b)
}

///|
test "random_downsample validates count and handles edges" {
  let cloud = numbered_cloud(4)
  assert_eq(expect_ok(cloud.random_downsample(0, 1)).points.length(), 0)
  assert_eq(expect_ok(cloud.random_downsample(4, 1)).points.length(), 4)
  let _ = expect_err(cloud.random_downsample(5, 1))
  let _ = expect_err(cloud.random_downsample(-1, 1))
}

///|
test "nearest_neighbor finds the closest point and its distance" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(10.0, 0.0, 0.0),
      @plykit.Point::new(3.0, 4.0, 0.0),
      @plykit.Point::new(0.0, 0.0, 2.0),
    ],
    labels: [],
  }
  match cloud.nearest_neighbor(@plykit.Point::new(0.0, 0.0, 0.0)) {
    Some((index, distance)) => {
      assert_eq(index, 2)
      assert_true(distance == 2.0)
    }
    None => assert_true(false)
  }
  let empty : @plykit.PointCloud = { points: [], labels: [], }
  assert_true(
    empty.nearest_neighbor(@plykit.Point::new(0.0, 0.0, 0.0)) is None,
  )
}

///|
test "radius_neighbors returns matches sorted by distance" {
  let cloud : @plykit.PointCloud = {
    points: [
      @plykit.Point::new(3.0, 4.0, 0.0),
      @plykit.Point::new(10.0, 0.0, 0.0),
      @plykit.Point::new(0.0, 0.0, 2.0),
      @plykit.Point::new(1.0, 0.0, 0.0),
    ],
    labels: [],
  }
  match cloud.radius_neighbors(@plykit.Point::new(0.0, 0.0, 0.0), 5.0) {
    Ok(indices) => {
      assert_eq(indices.length(), 3)
      assert_eq(indices[0], 3)
      assert_eq(indices[1], 2)
      assert_eq(indices[2], 0)
    }
    Err(_) => assert_true(false)
  }
}

///|
test "radius_neighbors validates radius and can match nothing" {
  let cloud = numbered_cloud(3)
  match cloud.radius_neighbors(@plykit.Point::new(100.0, 0.0, 0.0), 1.0) {
    Ok(indices) => assert_eq(indices.length(), 0)
    Err(_) => assert_true(false)
  }
  match cloud.radius_neighbors(@plykit.Point::new(0.0, 0.0, 0.0), -1.0) {
    Ok(_) => assert_true(false)
    Err(_) => ()
  }
}

///|
test "statistical_outlier_removal drops a far-away noise point" {
  // A tight 3x3 grid (spacing 0.1) plus one stray point at x=10.
  let points : Array[@plykit.Point] = []
  for i = 0; i < 3; i = i + 1 {
    for j = 0; j < 3; j = j + 1 {
      points.push(
        @plykit.Point::new(i.to_double() * 0.1, j.to_double() * 0.1, 0.0),
      )
    }
  }
  points.push(@plykit.Point::new(10.0, 10.0, 10.0))
  let cloud : @plykit.PointCloud = { points, labels: [], }
  let cleaned = expect_ok(cloud.statistical_outlier_removal(4, 1.0))
  assert_eq(cleaned.points.length(), 9)
}

///|
test "statistical_outlier_removal keeps a uniform cloud intact" {
  let cloud = numbered_cloud(6)
  let cleaned = expect_ok(cloud.statistical_outlier_removal(2, 2.0))
  assert_eq(cleaned.points.length(), 6)
}

///|
test "statistical_outlier_removal validates its parameters" {
  let cloud = numbered_cloud(4)
  let _ = expect_err(cloud.statistical_outlier_removal(0, 1.0))
  let _ = expect_err(cloud.statistical_outlier_removal(4, 1.0))
  let _ = expect_err(cloud.statistical_outlier_removal(2, -0.5))
}

///|
test "scalar_field column is retained as labels with a histogram" {
  let input =
    #|ply
    #|format ascii 1.0
    #|element vertex 5
    #|property float x
    #|property float y
    #|property float z
    #|property float scalar_field
    #|end_header
    #|0 0 0 7
    #|1 0 0 7
    #|2 0 0 3
    #|3 0 0 7
    #|4 0 0 3
    #|
  let cloud = expect_ok(@plykit.parse_ascii_ply(input))
  assert_true(cloud.has_labels())
  assert_eq(cloud.labels.length(), 5)
  assert_eq(cloud.labels[2], 3)
  let histogram = cloud.label_histogram()
  assert_eq(histogram.length(), 2)
  assert_true(histogram[0] == (3, 2))
  assert_true(histogram[1] == (7, 3))
}

///|
test "unlabeled clouds have an empty histogram" {
  let cloud = expect_ok(@plykit.parse_xyz("0 0 0\n1 1 1\n"))
  assert_true(!cloud.has_labels())
  assert_eq(cloud.label_histogram().length(), 0)
}

///|
test "labels survive crop, translate and PLY round-trip" {
  let input =
    #|ply
    #|format ascii 1.0
    #|element vertex 3
    #|property float x
    #|property float y
    #|property float z
    #|property int label
    #|end_header
    #|0 0 0 1
    #|5 5 5 2
    #|9 9 9 2
    #|
  let cloud = expect_ok(@plykit.parse_ascii_ply(input))
  let cropped = expect_ok(
    cloud.crop_to_box(
      @plykit.Point::new(0.0, 0.0, 0.0),
      @plykit.Point::new(6.0, 6.0, 6.0),
    ),
  )
  assert_eq(cropped.labels.length(), 2)
  assert_eq(cropped.labels[1], 2)
  let moved = cropped.translate(1.0, 0.0, 0.0)
  assert_true(moved.labels == cropped.labels)
  let reparsed = expect_ok(@plykit.parse_ascii_ply(cloud.to_ascii_ply()))
  assert_true(reparsed == cloud)
}
