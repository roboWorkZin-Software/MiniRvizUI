import { Download, MousePointer2, Trash2, Upload } from 'lucide-react'
import { useRef, useState } from 'react'
import { parseSemanticMap, transformTable } from '../semantic/semanticMap.js'

const tools = [
  ['select', 'Select / edit'],
  ['table', 'Rectangular table'],
  ['chair', 'Individual chair'],
  ['kitchen', 'Kitchen boundary'],
  ['corridor', 'Corridor boundary'],
  ['entrance', 'Entrance'],
  ['exit', 'Exit'],
  ['charging', 'Charging station'],
]

function Field({ label, value, type = 'text', step, min, max, onChange }) {
  return (
    <label className="semantic-field">
      <span>{label}</span>
      <input type={type} value={value ?? ''} step={step} min={min} max={max} onChange={(event) => onChange(type === 'number' ? Number(event.target.value) : event.target.value)} />
    </label>
  )
}

export default function AnnotationPanel({
  semanticMap, setSemanticMap, selectedObject, onSelect, activeTool, onToolChange, onDelete,
  persistenceError, semanticSyncError, mapReady, mapSignature, tableCandidates = [],
  selectedCandidate, selectedCandidateId, onSelectCandidate = () => {}, onConfirmCandidate = () => {},
  candidateError = '', candidateEdits, onCandidateEdit = () => {},
  tableSizeRange, onTableSizeRangeChange = () => {}, mapGeometryStatistics, mapGeometryError = '',
}) {
  const fileInput = useRef(null)
  const [fileError, setFileError] = useState('')
  const selected = selectedObject?.type === 'table'
    ? semanticMap.tables.find(({ id }) => id === selectedObject.id)
    : selectedObject?.type === 'chair'
      ? semanticMap.chairs.find(({ id }) => id === selectedObject.id)
      : selectedObject?.type === 'area'
        ? semanticMap.areas.find(({ id }) => id === selectedObject.id)
        : null
  const updateSelected = (property, value) => {
    if (!selected) return
    if (property === 'id') {
      const id = value.trim().toUpperCase()
      const allIds = [
        ...semanticMap.tables,
        ...semanticMap.chairs,
        ...semanticMap.areas,
      ].map(({ id: objectId }) => objectId)
      allIds.push(...semanticMap.tables.flatMap((table) => table.chairs.map(({ id }) => id)))
      const currentChairIds = new Set(selected.chairs?.map(({ id: chairId }) => chairId) || [])
      const nextChairIds = selectedObject.type === 'table'
        ? selected.chairs.map((_, index) => `${id}_CHAIR_${String(index + 1).padStart(2, '0')}`)
        : []
      const chairIdConflict = nextChairIds.some((chairId) => (
        allIds.includes(chairId) && !currentChairIds.has(chairId)
      ))
      if (!/^[A-Z][A-Z0-9_-]*$/.test(id)) {
        setFileError('Use a letter followed by letters, numbers, underscores, or hyphens.')
        return
      }
      if (allIds.some((objectId) => objectId === id && objectId !== selected.id)) {
        setFileError(`ID ${value} already exists.`)
        return
      }
      if (chairIdConflict) {
        setFileError('The new table ID would conflict with an existing chair ID.')
        return
      }
      if (selectedObject.type === 'table') {
        setFileError('')
        setSemanticMap((current) => ({
          ...current,
          tables: current.tables.map((table) => table.id === selected.id
            ? {
              ...table,
              id,
              chairs: table.chairs.map((chair, index) => ({
                ...chair,
                id: `${id}_CHAIR_${String(index + 1).padStart(2, '0')}`,
              })),
            }
            : table),
        }))
        onSelect({ ...selectedObject, id })
        return
      }
    }
    setFileError('')
    if (selectedObject.type === 'table' && property !== 'id') {
      setSemanticMap((current) => ({
        ...current,
        tables: current.tables.map((table) => table.id === selected.id
          ? transformTable(table, { [property]: value })
          : table),
      }))
      return
    }
    if (selectedObject.type === 'chair') {
      setSemanticMap((current) => ({
        ...current,
        chairs: current.chairs.map((chair) => chair.id === selected.id
          ? { ...chair, [property]: value }
          : chair),
      }))
      return
    }
    if (selectedObject.type === 'table') {
      setSemanticMap((current) => ({
        ...current,
        tables: current.tables.map((table) => table.id === selected.id
          ? { ...table, id: value }
          : table),
      }))
      return
    }
    setSemanticMap((current) => ({
      ...current,
      areas: current.areas.map((object) => object.id === selected.id
        ? { ...object, [property]: value }
        : object),
    }))
    if (property === 'id') onSelect({ ...selectedObject, id: value })
  }
  const updateTable = (property, value) => {
    if (property !== 'chairCount') {
      updateSelected(property, value)
      return
    }
    const table = selected
    const count = Number.isFinite(value) ? Math.max(0, Math.min(12, Math.round(value))) : 0
    const otherIds = [
      ...semanticMap.tables.filter((object) => object.id !== table.id),
      ...semanticMap.chairs,
      ...semanticMap.areas,
    ].map(({ id }) => id)
    otherIds.push(...semanticMap.tables
      .filter((object) => object.id !== table.id)
      .flatMap((object) => object.chairs.map(({ id }) => id)))
    const sideCount = Math.ceil(count / 2)
    const chairs = Array.from({ length: count }, (_, index) => {
      const side = index < sideCount ? -1 : 1
      const offsetIndex = index < sideCount ? index : index - sideCount
      const localX = sideCount === 1 ? 0 : (offsetIndex - (sideCount - 1) / 2) * Math.min(0.42, table.width / sideCount)
      const localY = side * (table.length / 2 + 0.24)
      const cos = Math.cos(table.yaw || 0)
      const sin = Math.sin(table.yaw || 0)
      return {
        id: `${table.id}_CHAIR_${String(index + 1).padStart(2, '0')}`,
        x: table.x + localX * cos - localY * sin,
        y: table.y + localX * sin + localY * cos,
        yaw: (table.yaw || 0) + (side < 0 ? -Math.PI / 2 : Math.PI / 2),
      }
    })
    if (chairs.some(({ id }) => otherIds.includes(id))) {
      setFileError('The selected table would create a chair ID that already exists.')
      return
    }
    setFileError('')
    setSemanticMap((current) => ({
      ...current,
      tables: current.tables.map((object) => object.id === table.id
        ? { ...object, chairCount: count, chairs }
        : object),
    }))
  }
  const exportJson = () => {
    const blob = new Blob([JSON.stringify(semanticMap, null, 2)], { type: 'application/json' })
    const url = URL.createObjectURL(blob)
    const link = document.createElement('a')
    link.href = url
    link.download = 'pengro-semantic-map.json'
    link.click()
    window.setTimeout(() => URL.revokeObjectURL(url), 1000)
  }
  const importJson = async (event) => {
    const [file] = event.target.files || []
    if (!file) return
    try {
      const imported = parseSemanticMap(JSON.parse(await file.text()))
      if (imported.mapSignature && imported.mapSignature !== mapSignature) {
        throw new Error('This JSON belongs to a different occupancy grid. Connect to its map before importing.')
      }
      imported.mapSignature = mapSignature
      setSemanticMap(imported)
      onSelect(null)
      setFileError('')
    } catch (error) {
      setFileError(error.message)
    } finally {
      event.target.value = ''
    }
  }
  const canConfirmCandidate = selectedCandidate && candidateEdits
    && /^[A-Z][A-Z0-9_-]*$/.test(candidateEdits.id)
    && Number.isFinite(candidateEdits.width) && candidateEdits.width > 0
    && Number.isFinite(candidateEdits.length) && candidateEdits.length > 0

  return (
    <aside className="semantic-panel" aria-label="Map annotation tools">
      <section className="panel-card">
        <div className="panel-title"><span className="panel-title-left"><MousePointer2 size={14} />Map annotations</span><span className="panel-count">SLAM MAP</span></div>
        <p className="semantic-note">Annotations are manual and stored separately from the received occupancy grid.</p>
        {!mapReady && <p className="semantic-warning">Waiting for an occupancy grid before placing map annotations.</p>}
        <div className="annotation-tools">
          {tools.map(([tool, label]) => (
            <button type="button" key={tool} className={`annotation-tool ${activeTool === tool ? 'active' : ''}`} disabled={!mapReady} onClick={() => onToolChange(tool)}>
              {label}
            </button>
          ))}
        </div>
      </section>

      <section className="panel-card">
        <div className="panel-title">
          <span className="panel-title-left">Table candidates</span>
          <span className="panel-count">{tableCandidates.length} REVIEW</span>
        </div>
        <p className="semantic-note">Candidates are extracted from occupied /map contours. Footprint dimensions are estimates; review before assigning a Table ID.</p>
        {mapGeometryError ? (
          <p className="connection-error" role="alert">{mapGeometryError}</p>
        ) : (
          <>
            <p className="semantic-note">
              {mapGeometryStatistics?.regionCount || 0} occupied regions ·{' '}
              {mapGeometryStatistics?.rejectedCount || 0} rejected by table criteria ·{' '}
              {mapGeometryStatistics?.noiseRegionCount || 0} small noise regions omitted
            </p>
            {Object.entries(mapGeometryStatistics?.rejectionReasons || {}).length > 0 && (
              <p className="semantic-note">
                Rejected: {Object.entries(mapGeometryStatistics.rejectionReasons)
                  .map(([reason, count]) => `${reason.replaceAll('_', ' ')} (${count})`)
                  .join(' · ')}
              </p>
            )}
          </>
        )}
        <div className="semantic-field-row candidate-size-range">
          <Field label="Min side (m)" type="number" step="0.05" min="0.1" value={tableSizeRange.min} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, min: value })} />
          <Field label="Max side (m)" type="number" step="0.05" min="0.1" value={tableSizeRange.max} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, max: value })} />
        </div>
        <div className="semantic-field-row candidate-size-range">
          <Field label="Min perimeter (m)" type="number" step="0.1" min="0.1" value={tableSizeRange.minPerimeter} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, minPerimeter: value })} />
          <Field label="Max perimeter (m)" type="number" step="0.1" min="0.1" value={tableSizeRange.maxPerimeter} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, maxPerimeter: value })} />
        </div>
        <div className="semantic-field-row candidate-size-range">
          <Field label="Min rectangularity" type="number" step="0.05" min="0" max="1" value={tableSizeRange.minRectangularity} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, minRectangularity: value })} />
          <Field label="Min side coverage" type="number" step="0.05" min="0" max="1" value={tableSizeRange.minBoundaryCoverage} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, minBoundaryCoverage: value })} />
        </div>
        <div className="semantic-field-row candidate-size-range">
          <Field label="Min observed boundary" type="number" step="0.05" min="0" max="1" value={tableSizeRange.minObservedBoundaryCoverage} onChange={(value) => onTableSizeRangeChange({ ...tableSizeRange, minObservedBoundaryCoverage: value })} />
          <span className="semantic-note">Unknown-facing edges do not count as observed.</span>
        </div>
        {tableCandidates.length ? (
          <div className="table-candidate-list">
            {tableCandidates.map((candidate) => (
              <button
                type="button"
                key={candidate.id}
                className={`table-candidate-option ${candidate.id === selectedCandidateId ? 'selected' : ''}`}
                onClick={() => onSelectCandidate(candidate.id)}
              >
                <strong>{candidate.width.toFixed(2)} × {candidate.length.toFixed(2)} m</strong>
                <span>
                  Occupied area {candidate.area.toFixed(2)} m² · perimeter {candidate.perimeter.toFixed(2)} m
                  <br />
                  Rectangularity {candidate.rectangularity.toFixed(2)} · observed sides {candidate.observedBoundaryCoverage.toFixed(2)}
                </span>
              </button>
            ))}
          </div>
        ) : <p className="semantic-note">No occupied regions match the current size range.</p>}
        {selectedCandidate && candidateEdits && (
          <div className="semantic-fields candidate-confirm-fields">
            <p className="semantic-warning">Estimated footprint from occupied map cells. Review and correct its dimensions before assigning a Table ID.</p>
            <Field label="Table ID" value={candidateEdits.id} onChange={(value) => onCandidateEdit('id', value.trim().toUpperCase())} />
            <div className="semantic-field-row">
              <Field label="Width (m)" type="number" min="0.1" step="0.05" value={candidateEdits.width} onChange={(value) => onCandidateEdit('width', value)} />
              <Field label="Length (m)" type="number" min="0.1" step="0.05" value={candidateEdits.length} onChange={(value) => onCandidateEdit('length', value)} />
            </div>
            <button type="button" className="button-primary semantic-add-button" disabled={!canConfirmCandidate} onClick={() => onConfirmCandidate(selectedCandidate, candidateEdits)}>
              Confirm candidate
            </button>
            {candidateError && <p className="connection-error" role="alert">{candidateError}</p>}
          </div>
        )}
      </section>

      <section className="panel-card">
        <div className="panel-title"><span className="panel-title-left">Selected annotation</span>
          {selected && <button type="button" className="panel-action danger-action" onClick={onDelete}><Trash2 size={12} /> Delete</button>}
        </div>
        {!selected && <p className="semantic-note">Choose a drawing tool, then place it on the map. Select an object to edit it.</p>}
        {selectedObject?.type === 'table' && selected && (
          <div className="semantic-fields">
            <Field label="Table ID" value={selected.id} onChange={(value) => updateSelected('id', value.trim().toUpperCase())} />
            <div className="semantic-field-row">
              <Field label="Position X (m)" type="number" step="0.01" value={selected.x} onChange={(value) => updateSelected('x', value)} />
              <Field label="Position Y (m)" type="number" step="0.01" value={selected.y} onChange={(value) => updateSelected('y', value)} />
            </div>
            <div className="semantic-field-row">
              <Field label="Width (m)" type="number" step="0.05" min="0.4" value={selected.width} onChange={(value) => updateSelected('width', Math.max(0.4, value))} />
              <Field label="Length (m)" type="number" step="0.05" min="0.4" value={selected.length} onChange={(value) => updateSelected('length', Math.max(0.4, value))} />
            </div>
            <div className="semantic-field-row">
              <Field label="Orientation (rad)" type="number" step="0.05" value={selected.yaw || 0} onChange={(value) => updateSelected('yaw', value)} />
              <Field label="Chairs" type="number" min="0" step="1" value={selected.chairCount} onChange={updateTable} />
            </div>
            <div className="semantic-readonly">Occupancy <strong className="occupancy-unknown">{selected.occupancy || 'UNKNOWN'}</strong></div>
            <div className="semantic-readonly">Detection <strong>{selected.detectionStatus || 'manual'}</strong></div>
            <div className="semantic-readonly">Confirmation <strong>{selected.confirmationStatus || 'confirmed'}</strong></div>
            {selected.mapGeometry && (
              <div className="semantic-readonly">
                Map evidence <strong>
                  {selected.mapGeometry.observedArea.toFixed(2)} m² ·{' '}
                  {selected.mapGeometry.observedPerimeter.toFixed(2)} m perimeter ·{' '}
                  {Math.round(selected.mapGeometry.confidence * 100)}% geometry score
                </strong>
              </div>
            )}
          </div>
        )}
        {selectedObject?.type === 'area' && selected && (
          <div className="semantic-fields">
            <Field label="Label" value={selected.label} onChange={(value) => updateSelected('label', value)} />
            {selected.kind === 'marker' ? (
              <>
                <div className="semantic-field-row">
                  <Field label="Position X (m)" type="number" step="0.01" value={selected.x} onChange={(value) => updateSelected('x', value)} />
                  <Field label="Position Y (m)" type="number" step="0.01" value={selected.y} onChange={(value) => updateSelected('y', value)} />
                </div>
                <Field label="Orientation (rad)" type="number" step="0.05" value={selected.yaw || 0} onChange={(value) => updateSelected('yaw', value)} />
              </>
            ) : (
              <>
                <div className="semantic-field-row">
                  <Field label="Center X (m)" type="number" step="0.01" value={selected.x} onChange={(value) => updateSelected('x', value)} />
                  <Field label="Center Y (m)" type="number" step="0.01" value={selected.y} onChange={(value) => updateSelected('y', value)} />
                </div>
                <div className="semantic-field-row">
                  <Field label="Width (m)" type="number" step="0.05" min="0.2" value={selected.width} onChange={(value) => updateSelected('width', Math.max(0.2, value))} />
                  <Field label="Length (m)" type="number" step="0.05" min="0.2" value={selected.length} onChange={(value) => updateSelected('length', Math.max(0.2, value))} />
                </div>
                <Field label="Orientation (rad)" type="number" step="0.05" value={selected.yaw || 0} onChange={(value) => updateSelected('yaw', value)} />
              </>
            )}
          </div>
        )}
        {selectedObject?.type === 'chair' && selected && (
          <div className="semantic-fields">
            <div className="semantic-readonly">Individual chair · {selected.id}</div>
            <div className="semantic-field-row">
              <Field label="Position X (m)" type="number" step="0.01" value={selected.x} onChange={(value) => updateSelected('x', value)} />
              <Field label="Position Y (m)" type="number" step="0.01" value={selected.y} onChange={(value) => updateSelected('y', value)} />
            </div>
            <div className="semantic-field-row">
              <Field label="Width (m)" type="number" min="0.15" step="0.05" value={selected.width || 0.3} onChange={(value) => updateSelected('width', Math.max(0.15, value))} />
              <Field label="Length (m)" type="number" min="0.15" step="0.05" value={selected.length || 0.3} onChange={(value) => updateSelected('length', Math.max(0.15, value))} />
            </div>
            <Field label="Orientation (rad)" type="number" step="0.05" value={selected.yaw || 0} onChange={(value) => updateSelected('yaw', value)} />
          </div>
        )}
      </section>

      <section className="panel-card semantic-file-card">
        <div className="panel-title"><span className="panel-title-left">Semantic map file</span><span className="panel-count">JSON</span></div>
        <p className="semantic-note">Changes are saved in this browser and persist across restarts. Export a JSON backup to share or move this map.</p>
        <div className="semantic-file-actions">
          <button type="button" className="button-secondary" onClick={exportJson}><Download size={12} /> Export JSON</button>
          <button type="button" className="button-secondary" onClick={() => fileInput.current?.click()}><Upload size={12} /> Import JSON</button>
          <input ref={fileInput} className="visually-hidden" type="file" accept="application/json,.json" onChange={importJson} />
        </div>
        {persistenceError && <p className="connection-error" role="alert">{persistenceError}</p>}
        {semanticSyncError && <p className="connection-error" role="alert">{semanticSyncError}</p>}
        {fileError && <p className="connection-error" role="alert">{fileError}</p>}
      </section>
    </aside>
  )
}
