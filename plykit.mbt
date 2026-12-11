///|
/// PlyKit: a lightweight point-cloud preprocessing toolkit for MoonBit.
///
/// MVP scope:
/// - Parse ASCII PLY (vertex element), tolerating extra property columns
///   such as colors (`red`/`green`/`blue`), normals (`nx`/`ny`/`nz`) and
///   semantic labels (`scalar_field`/`label`) by locating `x`/`y`/`z`
///   through the header property order.
/// - Basic statistics: point count, axis-aligned bounding box, centroid.
/// - Voxel-grid downsampling that keeps the centroid of each voxel.
/// - Serialize back to an ASCII PLY string.
///
/// All fallible operations return `Result[_, String]` with a human-readable
/// error message instead of raising, so callers can decide how to report.

///|
/// A single 3D point.
#derive(Eq, Debug)
pub(all) struct Point {
  x : Double
  y : Double
  z : Double
}

///|
/// Convenience constructor for `Point`.
pub fn Point::new(x : Double, y : Double, z : Double) -> Point {
  { x, y, z, }
}

///|
/// An ordered collection of points, with optional per-point semantic
/// labels (for example heritage-scan classes from a `scalar_field`
/// column). `labels` is either empty (unlabeled cloud) or the same
/// length as `points`; label -1 means "unlabeled point" inside an
/// otherwise labeled cloud.
#derive(Eq, Debug)
pub(all) struct PointCloud {
  points : Array[Point]
  labels : Array[Int32]
}

///|
/// Build a cloud from points and labels (labels may be empty).
fn make_cloud(points : Array[Point], labels : Array[Int32]) -> PointCloud {
  { points, labels, }
}

///|
/// Copy of a cloud's labels, or empty when unlabeled / inconsistent.
fn copy_labels(cloud : PointCloud) -> Array[Int32] {
  let labels : Array[Int32] = []
  if cloud.labels.length() == cloud.points.length() {
    for label in cloud.labels {
      labels.push(label)
    }
  }
  labels
}

///|
/// Summary statistics of a point cloud.
#derive(Eq, Debug)
pub(all) struct Stats {
  /// Number of points.
  count : Int32
  /// Minimum corner of the axis-aligned bounding box.
  min : Point
  /// Maximum corner of the axis-aligned bounding box.
  max : Point
  /// Mean position of all points.
  centroid : Point
}

///|
/// Split a line on runs of whitespace. Empty tokens are dropped.
fn split_ws(line : String) -> Array[String] {
  let tokens : Array[String] = []
  let mut current = ""
  for ch in line {
    if ch.is_whitespace() {
      if !current.is_empty() {
        tokens.push(current)
        current = ""
      }
    } else {
      current += ch.to_string()
    }
  }
  if !current.is_empty() {
    tokens.push(current)
  }
  tokens
}

///|
/// Parse a `Double`, converting the raised parse error into `Err`.
fn parse_double_token(
  token : String,
  context : String,
) -> Result[Double, String] {
  let value : Double = @string.parse_double(token) catch {
    _ => return Err("invalid number '\{token}' in \{context}")
  }
  Ok(value)
}

///|
/// Parse an `Int`, converting the raised parse error into `Err`.
fn parse_int_token(token : String, context : String) -> Result[Int32, String] {
  let value : Int32 = @string.parse_int(token) catch {
    _ => return Err("invalid integer '\{token}' in \{context}")
  }
  Ok(value)
}

///|
/// Find the column index of a property name, or -1 when absent.
fn property_index(properties : Array[String], name : String) -> Int32 {
  for i = 0; i < properties.length(); i = i + 1 {
    if properties[i] == name {
      return i
    }
  }
  -1
}

///|
/// Parse an ASCII PLY document into a `PointCloud`.
///
/// Supported header lines: `ply`, `format ascii 1.0`, `comment ...`,
/// `obj_info ...`, `element vertex N` and scalar `property <type> <name>`
/// entries for the vertex element. Extra vertex properties (colors,
/// normals, labels, ...) are skipped by column position. Elements declared
/// after `vertex` (for example `face`) have their data rows ignored.
/// Binary PLY and `property list` on vertices are rejected with an error.
pub fn parse_ascii_ply(input : String) -> Result[PointCloud, String] {
  let raw_lines = input.split("\n").to_array()
  let lines : Array[String] = []
  for raw in raw_lines {
    lines.push(raw.trim().to_owned())
  }
  let mut cursor = 0
  // Skip leading blank lines, then require the `ply` magic.
  while cursor < lines.length() && lines[cursor].is_empty() {
    cursor += 1
  }
  if cursor >= lines.length() || lines[cursor] != "ply" {
    return Err("not a PLY file: missing 'ply' magic line")
  }
  cursor += 1
  let mut vertex_count = -1
  let mut vertex_seen = false
  let mut current_element = ""
  let properties : Array[String] = []
  let mut header_done = false
  while cursor < lines.length() && !header_done {
    let line = lines[cursor]
    cursor += 1
    if line.is_empty() {
      continue
    }
    let tokens = split_ws(line)
    match tokens[0] {
      "format" =>
        if tokens.length() < 2 || tokens[1] != "ascii" {
          return Err(
            "unsupported PLY format '\{line}': only 'format ascii 1.0' is supported",
          )
        }
      "comment" | "obj_info" => ()
      "element" => {
        if tokens.length() != 3 {
          return Err("malformed element line: '\{line}'")
        }
        current_element = tokens[1]
        if current_element == "vertex" {
          if vertex_seen {
            return Err("duplicate 'element vertex' declaration")
          }
          vertex_seen = true
          match parse_int_token(tokens[2], "element vertex") {
            Ok(n) =>
              if n < 0 {
                return Err("vertex count must not be negative: \{n}")
              } else {
                vertex_count = n
              }
            Err(e) => return Err(e)
          }
        } else if !vertex_seen {
          return Err(
            "element '\{current_element}' declared before 'vertex' is not supported",
          )
        }
      }
      "property" =>
        if current_element == "vertex" {
          if tokens.length() >= 2 && tokens[1] == "list" {
            return Err(
              "list properties on vertices are not supported: '\{line}'",
            )
          }
          if tokens.length() != 3 {
            return Err("malformed property line: '\{line}'")
          }
          properties.push(tokens[2])
        }
      "end_header" => header_done = true
      _ => return Err("unrecognized PLY header line: '\{line}'")
    }
  }
  if !header_done {
    return Err("truncated PLY file: missing 'end_header'")
  }
  if !vertex_seen {
    return Err("PLY header declares no 'element vertex'")
  }
  let x_index = property_index(properties, "x")
  let y_index = property_index(properties, "y")
  let z_index = property_index(properties, "z")
  if x_index < 0 || y_index < 0 || z_index < 0 {
    return Err(
      "vertex properties must include x, y and z, got \{properties.length()} properties without all of x/y/z",
    )
  }
  let mut label_index = property_index(properties, "scalar_field")
  if label_index < 0 {
    label_index = property_index(properties, "label")
  }
  let points : Array[Point] = []
  let labels : Array[Int32] = []
  while points.length() < vertex_count {
    if cursor >= lines.length() {
      return Err(
        "truncated PLY file: expected \{vertex_count} vertices, got \{points.length()}",
      )
    }
    let line = lines[cursor]
    cursor += 1
    if line.is_empty() {
      continue
    }
    let tokens = split_ws(line)
    if tokens.length() < properties.length() {
      return Err(
        "vertex row \{points.length()} has \{tokens.length()} columns, expected at least \{properties.length()}: '\{line}'",
      )
    }
    let context = "vertex row \{points.length()}"
    let x = match parse_double_token(tokens[x_index], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    let y = match parse_double_token(tokens[y_index], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    let z = match parse_double_token(tokens[z_index], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    points.push(Point::new(x, y, z))
    if label_index >= 0 {
      // Labels arrive as floats in heritage exports (e.g. `7` or `7.0`).
      match parse_double_token(tokens[label_index], context) {
        Ok(v) => labels.push(v.to_int())
        Err(e) => return Err(e)
      }
    }
  }
  Ok(make_cloud(points, labels))
}

///|
/// Compute point count, bounding box and centroid.
/// Returns `None` for an empty cloud.
pub fn PointCloud::stats(self : PointCloud) -> Stats? {
  if self.points.is_empty() {
    return None
  }
  let first = self.points[0]
  let mut min_x = first.x
  let mut min_y = first.y
  let mut min_z = first.z
  let mut max_x = first.x
  let mut max_y = first.y
  let mut max_z = first.z
  let mut sum_x = 0.0
  let mut sum_y = 0.0
  let mut sum_z = 0.0
  for p in self.points {
    if p.x < min_x {
      min_x = p.x
    }
    if p.y < min_y {
      min_y = p.y
    }
    if p.z < min_z {
      min_z = p.z
    }
    if p.x > max_x {
      max_x = p.x
    }
    if p.y > max_y {
      max_y = p.y
    }
    if p.z > max_z {
      max_z = p.z
    }
    sum_x += p.x
    sum_y += p.y
    sum_z += p.z
  }
  let n = self.points.length().to_double()
  Some({
    count: self.points.length(),
    min: Point::new(min_x, min_y, min_z),
    max: Point::new(max_x, max_y, max_z),
    centroid: Point::new(sum_x / n, sum_y / n, sum_z / n),
  })
}

///|
/// Accumulator for one voxel while downsampling.
priv struct VoxelAcc {
  mut sum_x : Double
  mut sum_y : Double
  mut sum_z : Double
  mut count : Int32
}

///|
/// Voxel-grid downsampling: space is divided into cubes of edge
/// `voxel_size`, and each occupied voxel is replaced by the centroid of
/// the points inside it. Output order follows first occupation of each
/// voxel, so results are deterministic for a given input order.
pub fn PointCloud::voxel_downsample(
  self : PointCloud,
  voxel_size : Double,
) -> Result[PointCloud, String] {
  if voxel_size <= 0.0 {
    return Err("voxel_size must be positive, got \{voxel_size}")
  }
  let voxels : Map[String, VoxelAcc] = Map([])
  let order : Array[String] = []
  for p in self.points {
    let ix = (p.x / voxel_size).floor().to_int()
    let iy = (p.y / voxel_size).floor().to_int()
    let iz = (p.z / voxel_size).floor().to_int()
    let key = "\{ix},\{iy},\{iz}"
    match voxels.get(key) {
      Some(acc) => {
        acc.sum_x += p.x
        acc.sum_y += p.y
        acc.sum_z += p.z
        acc.count += 1
      }
      None => {
        voxels[key] = { sum_x: p.x, sum_y: p.y, sum_z: p.z, count: 1, }
        order.push(key)
      }
    }
  }
  // Voxel centroids mix points, so labels are dropped in the output.
  let points : Array[Point] = []
  for key in order {
    match voxels.get(key) {
      Some(acc) => {
        let n = acc.count.to_double()
        points.push(Point::new(acc.sum_x / n, acc.sum_y / n, acc.sum_z / n))
      }
      None => ()
    }
  }
  Ok(make_cloud(points, []))
}

///|
/// Serialize the cloud as an ASCII PLY document with `x y z` properties.
pub fn PointCloud::to_ascii_ply(self : PointCloud) -> String {
  let labeled = self.labels.length() == self.points.length() &&
    !self.points.is_empty()
  let mut out = "ply\nformat ascii 1.0\ncomment generated by PlyKit\n"
  out += "element vertex \{self.points.length()}\n"
  out += "property float x\nproperty float y\nproperty float z\n"
  if labeled {
    out += "property int label\n"
  }
  out += "end_header\n"
  for i = 0; i < self.points.length(); i = i + 1 {
    let p = self.points[i]
    if labeled {
      out += "\{p.x} \{p.y} \{p.z} \{self.labels[i]}\n"
    } else {
      out += "\{p.x} \{p.y} \{p.z}\n"
    }
  }
  out
}

///|
/// Parse a plain-text XYZ point cloud: one point per line, coordinates
/// separated by whitespace and/or commas (for example `1.0, 2.0, 3.0` or
/// `1.0 2.0 3.0`). Blank lines and lines starting with `#` are skipped.
/// Columns after the first three (colors, labels, normals in heritage
/// scan exports) are ignored. A line with fewer than three columns or a
/// non-numeric coordinate is an error naming the offending line number.
pub fn parse_xyz(input : String) -> Result[PointCloud, String] {
  let points : Array[Point] = []
  let raw_lines = input.split("\n").to_array()
  for i = 0; i < raw_lines.length(); i = i + 1 {
    let line = raw_lines[i].trim().to_owned()
    if line.is_empty() || line.has_prefix("#") {
      continue
    }
    // Normalize commas to spaces so both separators work, even mixed.
    let mut normalized = ""
    for ch in line {
      normalized += if ch == ',' { " " } else { ch.to_string() }
    }
    let tokens = split_ws(normalized)
    if tokens.length() < 3 {
      return Err(
        "XYZ line \{i + 1} has \{tokens.length()} columns, expected at least 3: '\{line}'",
      )
    }
    let context = "XYZ line \{i + 1}"
    let x = match parse_double_token(tokens[0], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    let y = match parse_double_token(tokens[1], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    let z = match parse_double_token(tokens[2], context) {
      Ok(v) => v
      Err(e) => return Err(e)
    }
    points.push(Point::new(x, y, z))
  }
  Ok(make_cloud(points, []))
}

///|
/// Concatenate two clouds into a new one, preserving point order
/// (all points of `self`, then all points of `other`). Neither input
/// is modified. Useful for combining per-station scans of one building.
pub fn PointCloud::merge(
  self : PointCloud,
  other : PointCloud,
) -> PointCloud {
  let points : Array[Point] = []
  for p in self.points {
    points.push(p)
  }
  for p in other.points {
    points.push(p)
  }
  // Labels survive when either side is labeled; points from an
  // unlabeled side get -1 so lengths stay aligned.
  let self_labeled = self.labels.length() == self.points.length() &&
    !self.points.is_empty()
  let other_labeled = other.labels.length() == other.points.length() &&
    !other.points.is_empty()
  let labels : Array[Int32] = []
  if self_labeled || other_labeled {
    for i = 0; i < self.points.length(); i = i + 1 {
      labels.push(if self_labeled { self.labels[i] } else { -1 })
    }
    for i = 0; i < other.points.length(); i = i + 1 {
      labels.push(if other_labeled { other.labels[i] } else { -1 })
    }
  }
  make_cloud(points, labels)
}

///|
/// Translate every point by `(dx, dy, dz)`, returning a new cloud.
/// The rigid transform used to register scans into a shared frame.
pub fn PointCloud::translate(
  self : PointCloud,
  dx : Double,
  dy : Double,
  dz : Double,
) -> PointCloud {
  let points : Array[Point] = []
  for p in self.points {
    points.push(Point::new(p.x + dx, p.y + dy, p.z + dz))
  }
  make_cloud(points, copy_labels(self))
}

///|
/// Uniformly scale every point about the origin by `factor`
/// (for example 0.001 to convert millimetre scans to metres).
/// A zero factor would collapse the cloud to a point and is rejected;
/// negative factors mirror the cloud and are allowed.
pub fn PointCloud::scale(
  self : PointCloud,
  factor : Double,
) -> Result[PointCloud, String] {
  if factor == 0.0 {
    return Err("scale factor must not be zero")
  }
  let points : Array[Point] = []
  for p in self.points {
    points.push(Point::new(p.x * factor, p.y * factor, p.z * factor))
  }
  Ok(make_cloud(points, copy_labels(self)))
}

///|
/// Center of the axis-aligned bounding box described by these stats.
pub fn Stats::center(self : Stats) -> Point {
  Point::new(
    (self.min.x + self.max.x) / 2.0,
    (self.min.y + self.max.y) / 2.0,
    (self.min.z + self.max.z) / 2.0,
  )
}

///|
/// Extent (width, depth, height) of the bounding box: `max - min`
/// per axis. A single point has zero size on every axis.
pub fn Stats::size(self : Stats) -> Point {
  Point::new(
    self.max.x - self.min.x,
    self.max.y - self.min.y,
    self.max.z - self.min.z,
  )
}

///|
/// Keep only the points inside the axis-aligned box from `min` to `max`
/// (inclusive on every face), preserving order. This is how a single
/// mortise-and-tenon joint region is cut out of a whole-building scan.
/// A box whose `min` exceeds `max` on any axis is rejected.
pub fn PointCloud::crop_to_box(
  self : PointCloud,
  min : Point,
  max : Point,
) -> Result[PointCloud, String] {
  if min.x > max.x || min.y > max.y || min.z > max.z {
    return Err(
      "crop box min must not exceed max on any axis: min=(\{min.x}, \{min.y}, \{min.z}) max=(\{max.x}, \{max.y}, \{max.z})",
    )
  }
  let labeled = self.labels.length() == self.points.length()
  let points : Array[Point] = []
  let labels : Array[Int32] = []
  for i = 0; i < self.points.length(); i = i + 1 {
    let p = self.points[i]
    if p.x >= min.x &&
      p.x <= max.x &&
      p.y >= min.y &&
      p.y <= max.y &&
      p.z >= min.z &&
      p.z <= max.z {
      points.push(p)
      if labeled {
        labels.push(self.labels[i])
      }
    }
  }
  Ok(make_cloud(points, labels))
}

///|
/// One step of a small linear congruential generator (glibc constants,
/// modulus 2^31). Kept dependency-free and fully deterministic: the
/// same seed always produces the same sequence on every platform.
fn lcg_next(state : Int64) -> Int64 {
  (state * 1103515245L + 12345L) % 2147483648L
}

///|
/// Randomly keep `count` points, chosen by a seeded shuffle
/// (Fisher-Yates over point indices driven by `lcg_next`).
/// The same `seed` always selects the same points, so experiments are
/// reproducible; selected points keep their original relative order.
/// `count` must be between 0 and the number of points, inclusive.
pub fn PointCloud::random_downsample(
  self : PointCloud,
  count : Int32,
  seed : Int32,
) -> Result[PointCloud, String] {
  let n = self.points.length()
  if count < 0 || count > n {
    return Err(
      "random_downsample count must be between 0 and \{n}, got \{count}",
    )
  }
  let indices : Array[Int32] = []
  for i = 0; i < n; i = i + 1 {
    indices.push(i)
  }
  // Normalize any seed (including negatives) into [0, 2^31).
  let mut state = seed.to_int64() % 2147483648L
  if state < 0L {
    state += 2147483648L
  }
  if state == 0L {
    state = 1L
  }
  // Fisher-Yates shuffle from the last index downwards.
  for i = n - 1; i > 0; i = i - 1 {
    state = lcg_next(state)
    let j = (state % (i + 1).to_int64()).to_int()
    let tmp = indices[i]
    indices[i] = indices[j]
    indices[j] = tmp
  }
  let chosen : Array[Int32] = []
  for i = 0; i < count; i = i + 1 {
    chosen.push(indices[i])
  }
  // Sort chosen indices so output preserves the original point order.
  for i = 1; i < chosen.length(); i = i + 1 {
    let value = chosen[i]
    let mut j = i - 1
    while j >= 0 && chosen[j] > value {
      chosen[j + 1] = chosen[j]
      j -= 1
    }
    chosen[j + 1] = value
  }
  let labeled = self.labels.length() == self.points.length()
  let points : Array[Point] = []
  let labels : Array[Int32] = []
  for index in chosen {
    points.push(self.points[index])
    if labeled {
      labels.push(self.labels[index])
    }
  }
  Ok(make_cloud(points, labels))
}

///|
/// Squared Euclidean distance between two points. Comparisons use the
/// squared form to avoid a square root per pair.
pub fn Point::distance_squared_to(self : Point, other : Point) -> Double {
  let dx = self.x - other.x
  let dy = self.y - other.y
  let dz = self.z - other.z
  dx * dx + dy * dy + dz * dz
}

///|
/// Euclidean distance between two points.
pub fn Point::distance_to(self : Point, other : Point) -> Double {
  self.distance_squared_to(other).sqrt()
}

///|
/// Index and distance of the point nearest to `query`, or `None` for an
/// empty cloud. Ties resolve to the lowest index. Brute force O(n):
/// fine for joint-sized crops, not a substitute for a kd-tree on
/// whole-building scans.
pub fn PointCloud::nearest_neighbor(
  self : PointCloud,
  query : Point,
) -> (Int32, Double)? {
  if self.points.is_empty() {
    return None
  }
  let mut best_index = 0
  let mut best_squared = self.points[0].distance_squared_to(query)
  for i = 1; i < self.points.length(); i = i + 1 {
    let squared = self.points[i].distance_squared_to(query)
    if squared < best_squared {
      best_squared = squared
      best_index = i
    }
  }
  Some((best_index, best_squared.sqrt()))
}

///|
/// Indices of all points within `radius` of `query` (inclusive),
/// sorted by ascending distance, ties by ascending index.
/// Brute force O(n + m log m) for m matches; a negative radius is
/// rejected.
pub fn PointCloud::radius_neighbors(
  self : PointCloud,
  query : Point,
  radius : Double,
) -> Result[Array[Int32], String] {
  if radius < 0.0 {
    return Err("radius must not be negative, got \{radius}")
  }
  let radius_squared = radius * radius
  let matches : Array[(Int32, Double)] = []
  for i = 0; i < self.points.length(); i = i + 1 {
    let squared = self.points[i].distance_squared_to(query)
    if squared <= radius_squared {
      matches.push((i, squared))
    }
  }
  // Insertion sort by (distance squared, index); match counts are small
  // for joint-sized neighborhoods.
  for i = 1; i < matches.length(); i = i + 1 {
    let value = matches[i]
    let mut j = i - 1
    while j >= 0 &&
      (matches[j].1 > value.1 ||
        (matches[j].1 == value.1 && matches[j].0 > value.0)) {
      matches[j + 1] = matches[j]
      j -= 1
    }
    matches[j + 1] = value
  }
  let indices : Array[Int32] = []
  for entry in matches {
    indices.push(entry.0)
  }
  Ok(indices)
}

///|
/// Statistical outlier removal, as in PCL: for each point, average the
/// distance to its `k` nearest neighbors; points whose mean distance
/// exceeds the global mean plus `std_ratio` standard deviations are
/// dropped as outliers (scan noise, stray reflections). Order of the
/// surviving points is preserved. Brute force O(n^2 log n), intended
/// for joint-sized crops after voxel downsampling.
/// Requires `1 <= k < point count` and `std_ratio >= 0`.
pub fn PointCloud::statistical_outlier_removal(
  self : PointCloud,
  k : Int32,
  std_ratio : Double,
) -> Result[PointCloud, String] {
  let n = self.points.length()
  if k < 1 || k >= n {
    return Err(
      "statistical_outlier_removal k must satisfy 1 <= k < \{n}, got \{k}",
    )
  }
  if std_ratio < 0.0 {
    return Err("std_ratio must not be negative, got \{std_ratio}")
  }
  let mean_distances : Array[Double] = []
  for i = 0; i < n; i = i + 1 {
    let distances : Array[Double] = []
    for j = 0; j < n; j = j + 1 {
      if j != i {
        distances.push(self.points[i].distance_to(self.points[j]))
      }
    }
    // Insertion sort ascending; only the first k entries are averaged.
    for a = 1; a < distances.length(); a = a + 1 {
      let value = distances[a]
      let mut b = a - 1
      while b >= 0 && distances[b] > value {
        distances[b + 1] = distances[b]
        b -= 1
      }
      distances[b + 1] = value
    }
    let mut sum = 0.0
    for a = 0; a < k; a = a + 1 {
      sum += distances[a]
    }
    mean_distances.push(sum / k.to_double())
  }
  let mut total = 0.0
  for d in mean_distances {
    total += d
  }
  let mean = total / n.to_double()
  let mut variance = 0.0
  for d in mean_distances {
    variance += (d - mean) * (d - mean)
  }
  variance = variance / n.to_double()
  let threshold = mean + std_ratio * variance.sqrt()
  let labeled = self.labels.length() == self.points.length()
  let points : Array[Point] = []
  let labels : Array[Int32] = []
  for i = 0; i < n; i = i + 1 {
    if mean_distances[i] <= threshold {
      points.push(self.points[i])
      if labeled {
        labels.push(self.labels[i])
      }
    }
  }
  Ok(make_cloud(points, labels))
}

///|
/// Whether this cloud carries per-point semantic labels.
pub fn PointCloud::has_labels(self : PointCloud) -> Bool {
  !self.points.is_empty() && self.labels.length() == self.points.length()
}

///|
/// Count points per semantic label, as `(label, count)` pairs sorted by
/// ascending label. Unlabeled clouds return an empty array. This is the
/// quick check for class balance before training a segmentation model
/// (for example how many points belong to each timber component class).
pub fn PointCloud::label_histogram(
  self : PointCloud,
) -> Array[(Int32, Int32)] {
  let histogram : Array[(Int32, Int32)] = []
  if !self.has_labels() {
    return histogram
  }
  for label in self.labels {
    let mut found = -1
    for i = 0; i < histogram.length(); i = i + 1 {
      if histogram[i].0 == label {
        found = i
      }
    }
    if found >= 0 {
      histogram[found] = (label, histogram[found].1 + 1)
    } else {
      histogram.push((label, 1))
    }
  }
  // Insertion sort by label ascending.
  for i = 1; i < histogram.length(); i = i + 1 {
    let value = histogram[i]
    let mut j = i - 1
    while j >= 0 && histogram[j].0 > value.0 {
      histogram[j + 1] = histogram[j]
      j -= 1
    }
    histogram[j + 1] = value
  }
  histogram
}
