///|
/// PlyKit demo: parse an embedded ASCII PLY sample (with color and
/// semantic-label columns, like a heritage timber scan), print its
/// statistics, voxel-downsample it, and print the resulting PLY.
/// Run with `moon run cmd/main` from the project root.

///|
fn sample_ply() -> String {
  let sample =
    #|ply
    #|format ascii 1.0
    #|comment mortise-and-tenon joint sample scan
    #|element vertex 8
    #|property float x
    #|property float y
    #|property float z
    #|property uchar red
    #|property uchar green
    #|property uchar blue
    #|property float scalar_field
    #|end_header
    #|0.00 0.00 0.00 180 140 100 1
    #|0.10 0.05 0.02 182 141 101 1
    #|0.20 0.10 0.04 179 139 99 1
    #|0.55 0.00 0.00 170 130 90 2
    #|0.65 0.08 0.03 172 132 92 2
    #|1.20 0.60 0.30 160 120 80 3
    #|1.30 0.70 0.35 161 121 81 3
    #|1.25 0.65 0.90 165 125 85 3
    #|
  sample
}

///|
fn format_point(p : @plykit.Point) -> String {
  "(\{p.x}, \{p.y}, \{p.z})"
}

///|
fn main {
  let cloud = match @plykit.parse_ascii_ply(sample_ply()) {
    Ok(cloud) => cloud
    Err(message) => {
      println("failed to parse sample PLY: \{message}")
      return
    }
  }
  match cloud.stats() {
    Some(stats) => {
      println("PlyKit demo: mortise-and-tenon joint sample")
      println("points:   \{stats.count}")
      println("bbox min: \{format_point(stats.min)}")
      println("bbox max: \{format_point(stats.max)}")
      println("centroid: \{format_point(stats.centroid)}")
    }
    None => println("sample cloud is empty")
  }
  // Semantic labels from the scalar_field column.
  let histogram = cloud.label_histogram()
  let mut hist_text = ""
  for entry in histogram {
    hist_text += "label \{entry.0}: \{entry.1} points; "
  }
  println("labels:   \{hist_text}")
  // Nearest point to the joint origin, and a crop around the tenon.
  match cloud.nearest_neighbor(@plykit.Point::new(0.0, 0.0, 0.0)) {
    Some((index, distance)) =>
      println("nearest to origin: index \{index}, distance \{distance}")
    None => ()
  }
  match cloud.crop_to_box(
    @plykit.Point::new(0.0, 0.0, 0.0),
    @plykit.Point::new(0.7, 0.2, 0.1),
  ) {
    Ok(cropped) =>
      println(
        "crop to tenon region: \{cropped.points.length()} points, labels kept: \{cropped.has_labels()}",
      )
    Err(message) => println("crop failed: \{message}")
  }
  match cloud.random_downsample(4, 42) {
    Ok(sampled) =>
      println(
        "random downsample (seed 42): \{sampled.points.length()} points, reproducible",
      )
    Err(message) => println("random downsample failed: \{message}")
  }
  let voxel_size = 0.5
  match cloud.voxel_downsample(voxel_size) {
    Ok(downsampled) => {
      println(
        "voxel downsample (size \{voxel_size}): \{cloud.points.length()} -> \{downsampled.points.length()} points",
      )
      println("downsampled PLY:")
      println(downsampled.to_ascii_ply())
    }
    Err(message) => println("downsample failed: \{message}")
  }
}
