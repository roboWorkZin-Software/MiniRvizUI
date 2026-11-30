import { useMemo, useRef, useState } from 'react'
import { emptySemanticMap, loadSemanticMaps, SEMANTIC_MAP_STORAGE_KEY } from '../semantic/semanticMap.js'

function getSavedMap(maps, mapKey, frame) {
  if (maps[mapKey]) return maps[mapKey]
  const matchingFrameMaps = Object.values(maps).filter((map) => map.frame === frame)
  return matchingFrameMaps.at(-1) || emptySemanticMap(frame)
}

export function useSemanticMap(frame = 'map', mapSignature = null) {
  const mapKey = mapSignature || `unmapped:${frame}`
  const [initialState] = useState(() => {
    try {
      return { maps: loadSemanticMaps(), error: '' }
    } catch (error) {
      return {
        maps: {},
        error: `Unable to load saved semantic map: ${error.message}`,
      }
    }
  })
  const [maps, setMaps] = useState(initialState.maps)
  const [persistenceError, setPersistenceError] = useState(initialState.error)
  const mapsRef = useRef(initialState.maps)
  const semanticMap = useMemo(
    () => getSavedMap(maps, mapKey, frame),
    [frame, mapKey, maps],
  )

  const setSemanticMap = (update) => {
    const currentMap = getSavedMap(mapsRef.current, mapKey, frame)
    const nextMap = typeof update === 'function' ? update(currentMap) : update
    const nextMaps = { ...mapsRef.current, [mapKey]: { ...nextMap, frame, mapSignature } }
    mapsRef.current = nextMaps
    setMaps(nextMaps)
    try {
      localStorage.setItem(SEMANTIC_MAP_STORAGE_KEY, JSON.stringify({ version: 1, maps: nextMaps }))
      setPersistenceError('')
    } catch (error) {
      setPersistenceError(`Unable to save semantic map: ${error.message}`)
    }
  }

  return { semanticMap, setSemanticMap, persistenceError }
}
