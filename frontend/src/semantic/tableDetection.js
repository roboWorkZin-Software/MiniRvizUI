import { analyzeOccupancyMap, DEFAULT_TABLE_SIZE_RANGE } from './mapGeometry.js'

export { DEFAULT_TABLE_SIZE_RANGE }

export function detectTableCandidates(map, options = {}) {
  const { minSize, maxSize, ...criteria } = options
  return analyzeOccupancyMap(map, {
    ...criteria,
    ...(Number.isFinite(minSize) ? { min: minSize } : {}),
    ...(Number.isFinite(maxSize) ? { max: maxSize } : {}),
  }).candidates
}
