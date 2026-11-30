function nextId(prefix, objects) {
  const used = new Set(objects.map(({ id }) => id.toUpperCase()))
  for (let number = 1; number < 10000; number += 1) {
    const id = `${prefix}_${String(number).padStart(2, '0')}`
    if (!used.has(id)) return id
  }
  throw new Error(`Unable to allocate a unique ${prefix} ID.`)
}

export function nextTableId(tables) {
  return nextId('TABLE', tables)
}

export function nextSemanticObjectId(prefix, objects) {
  return nextId(prefix, objects)
}
