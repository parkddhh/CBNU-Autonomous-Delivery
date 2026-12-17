const outboundStates = new Set(['READY_TO_DEPART', 'DRIVING_TO_DESTINATION', 'WAITING_FOR_RETURN'])
const returnStates = new Set(['STOPPING_FOR_RETURN', 'RETURNING_TO_START', 'RETURN_COMPLETED', 'RETURN_BLOCKED'])

// Keep the last delivery visible during return while an older UI server is still running.
export function deliveryDisplay({mission, route, destination}, previous) {
  if (!mission) return previous

  const {session, state, delivery_arrived} = mission
  const returning = returnStates.has(state)
  const sameDelivery = previous && previous.session === session
  return {
    session,
    arrived: delivery_arrived ?? (state === 'WAITING_FOR_RETURN' ||
      (returning && sameDelivery && previous.arrived)),
    destination: destination ?? (outboundStates.has(state) ? route?.at(-1) :
      returning && sameDelivery ? previous.destination : undefined),
  }
}
