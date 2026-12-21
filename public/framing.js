// Where the camera should aim: the box around nearly all of the map's points.
//
// A lidar map has a few stray points far outside the building (reflections, beams
// through windows), and each lands in a chunk of its own. A plain bounding box counts
// one of those as much as a whole room. Here every chunk counts by its points, and the
// outermost `trim` share is ignored at each end of each axis.
//
// chunks: iterable of { count, min: [x, y, z], max: [x, y, z] }. Returns null when empty.
export function framingBox(chunks, trim = 0.01) {
  const list = [...chunks].filter((c) => c.count > 0);
  const total = list.reduce((sum, c) => sum + c.count, 0);
  if (total === 0) return null;
  // The edge, coming in from one side, at which more than `trim` of the points are passed.
  const edge = (values, ascending) => {
    values.sort((a, b) => (ascending ? a.at - b.at : b.at - a.at));
    let seen = 0;
    for (const v of values) {
      seen += v.count;
      if (seen > total * trim) return v.at;
    }
    return values[values.length - 1].at;
  };
  const min = [0, 1, 2].map((axis) => edge(list.map((c) => ({ at: c.min[axis], count: c.count })), true));
  const max = [0, 1, 2].map((axis) => edge(list.map((c) => ({ at: c.max[axis], count: c.count })), false));
  return { min, max };
}
