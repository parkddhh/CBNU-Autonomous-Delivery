import { useEffect, useState, useMemo } from 'react'
import { MapContainer, TileLayer, CircleMarker, Popup, Polyline, useMap, Tooltip } from 'react-leaflet'
import proj4 from 'proj4'
import { target_xy as fixedReturnPoint } from '../../routes/common_return_prepared.json'
import { deliveryDisplay } from './liveDelivery.js'

function View({vehicle, route, follow, setFollow}) {
  const map = useMap()
  useEffect(() => {
    const stop = () => setFollow(false)
    map.on('dragstart', stop)
    return () => map.off('dragstart', stop)
  }, [map, setFollow])
  useEffect(() => {
    if (follow && vehicle) map.panTo(vehicle, {animate:false})
  }, [map, follow, vehicle])
  return <div className="absolute right-3 top-3 z-[1000] flex gap-2">
    <button className="bg-white text-slate-900 p-2 rounded-lg shadow font-bold" onClick={() => {
      setFollow(true)
      if (vehicle) map.setView(vehicle,20)
    }}>차량 중심</button>
    <button disabled={!route.length} className="bg-white text-slate-900 p-2 rounded-lg shadow font-bold" onClick={() => {
      setFollow(false)
      map.fitBounds(route,{padding:[35,35]})
    }}>전체 경로</button>
  </div>
}
const labels = {
  IDLE: '대기', READY_TO_DEPART: '출발 준비', DRIVING_TO_DESTINATION: '배송 중',
  WAITING_FOR_RETURN: '배송 도착', RETURNING_TO_START: '복귀 중', RETURN_COMPLETED: '복귀 완료',
  STOPPING_FOR_RETURN: '복귀 준비', RETURN_BLOCKED: '복귀 보류',
  DESTINATION_BLOCKED: '배송 보류', DESTINATION_REPLANNING: '경로 재탐색',
}
const startStates = new Set(['IDLE', 'WAITING_FOR_RETURN', 'RETURN_COMPLETED', 'RETURN_BLOCKED', 'DESTINATION_BLOCKED'])
const returnStates = new Set(['DRIVING_TO_DESTINATION', 'WAITING_FOR_RETURN', 'RETURN_BLOCKED', 'DESTINATION_BLOCKED'])
const routeCreatedNotice = '마지막 선택 목적지 경로 생성 완료'
const deliveryStorageKey = 'porter-live-delivery'

export default function Live() {
  const [follow, setFollow] = useState(true)
  const [data, setData] = useState({})
  const [place, setPlace] = useState('')
  const [pending, setPending] = useState(false)
  const [notice, setNotice] = useState(null)
  useEffect(() => {
    let active = true, timer
    let delivery
    try {
      delivery = JSON.parse(sessionStorage.getItem(deliveryStorageKey))
    } catch {
      // The live view can also run without browser storage.
    }
    async function refresh() {
      try {
        const response = await fetch('/status.json', {cache:'no-store', signal:AbortSignal.timeout(2000)})
        const next = await response.json()
        if (active) {
          const updated = deliveryDisplay(next, delivery)
          if (JSON.stringify(updated) !== JSON.stringify(delivery)) {
            delivery = updated
            try { sessionStorage.setItem(deliveryStorageKey, JSON.stringify(delivery)) } catch {}
          }
          setData({...next, delivery})
        }
      } catch {
        if (active) setData({error:true})
      }
      if (active) timer = setTimeout(refresh, 350)
    }
    refresh()
    return () => { active = false; clearTimeout(timer) }
  }, [])
  const {mission, drive, gps, origin, projection} = data
  const places = data.places || []
  const selected = places.find(p => p.name === place)
  const retry = !drive && ['READY_TO_DEPART', 'DRIVING_TO_DESTINATION'].includes(mission?.state)
  const retryReturn = !drive && mission?.state === 'RETURNING_TO_START'
  const available = data.commands_ready && !pending && !data.error
  const starting = data.launch?.pending && !drive
  const moving = Number(drive?.speed) >= .54
  const deliveryStatus = mission && data.delivery?.arrived ? '배송완료' :
    mission?.state === 'DRIVING_TO_DESTINATION' ? '배송중' : ''
  async function command(action) {
    setPending(true)
    setNotice(null)
    try {
      const response = await fetch('/command', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action, place}),
        signal: AbortSignal.timeout(8500),
      })
      const result = await response.json()
      if (!response.ok) throw new Error(result.error)
      if (action === 'reset') {
        setPlace('')
        setFollow(true)
      } else if (result.message !== routeCreatedNotice) setNotice({text:result.message})
    } catch (error) {
      setNotice({text:error.name === 'TimeoutError' ? '응답 시간이 초과됐습니다. 현재 배송 상태를 확인하세요.' : error.message, error:true})
    } finally {
      setPending(false)
    }
  }
  const convert = ([x,y]) => proj4(projection, 'WGS84', [x+origin[0], y+origin[1]]).reverse()
  const key = JSON.stringify([data.route, origin, projection])
  const route = useMemo(() => (data.route || []).map(convert), [key])
  const vehicle = gps && convert(gps)
  const selectedPoint = selected && origin && projection && convert([selected.x, selected.y])
  const destination = mission && data.delivery?.destination ? convert(data.delivery.destination) : selectedPoint
  const returnPoint = origin && projection && convert(data.return_point ?? fixedReturnPoint)
  const center = vehicle || destination || returnPoint || [36.6283,127.4565]
  return <div className="min-h-screen bg-slate-50">
    <header className="bg-white border-b border-slate-200 p-3">
      <h1 className="font-bold text-2xl">CBNU <span className="text-rose-700">자율배송서비스</span></h1>
    </header>
    <main className="max-w-7xl mx-auto px-5 py-2">
      <h2 className="text-2xl font-bold my-1">{data.error ? 'UI 서버 연결 끊김' : labels[mission?.state] || mission?.state || '배송 정보 대기 중'}</h2>
      {mission?.reason && mission.reason !== routeCreatedNotice && <p>{mission.reason}</p>}
      <div className="my-3 flex flex-wrap items-end gap-3 rounded-xl border border-slate-200 bg-white p-3">
        <label className="grid flex-1 min-w-52 gap-1 text-sm font-semibold" htmlFor="live-destination">
          목적지
          <select id="live-destination" value={place} onChange={event => setPlace(event.target.value)}
            disabled={!places.length || pending} className="rounded-lg border border-slate-300 px-3 py-2">
            <option value="">배달 장소를 선택하세요</option>
            {places.map(p => <option key={p.name} value={p.name}>{p.name}</option>)}
          </select>
        </label>
        <button type="button" disabled={!available || !selected || !(startStates.has(mission?.state) || retry)}
          onClick={() => command('start')} className="rounded-lg bg-blue-700 px-5 py-2 font-bold text-white disabled:opacity-40">출발</button>
        <button type="button" disabled={!available || !mission?.initial_position_saved || !(returnStates.has(mission.state) || retryReturn)}
          onClick={() => command('return')} className="rounded-lg border border-slate-300 px-5 py-2 font-bold disabled:opacity-40">복귀</button>
        <button type="button" disabled={!available || !mission || starting || moving}
          onClick={() => command('reset')} className="rounded-lg border border-slate-300 px-5 py-2 font-bold disabled:opacity-40">초기화</button>
      </div>
      <p role="status" className={notice?.error || data.launch?.error ? 'text-red-700' : 'text-slate-700'}>
        {data.launch?.error || (pending ? '요청 처리 중' : '') ||
          (starting ? '정차 및 주행 준비 확인 중' : '') || notice?.text ||
          (!data.error && mission && !data.commands_ready ? '지도 제어 연결 대기 중' : '')}
      </p>
      <div className="grid grid-cols-2 md:grid-cols-4 gap-3 my-2">
        {[['주행 상태',drive?.state],['현재 속도',drive?.speed && drive.speed+' km/h'],['남은 거리',drive?.remaining && drive.remaining+' m'],['배송현황',deliveryStatus]].map(([name,value]) =>
          <div key={name} className="rounded-2xl bg-white border border-slate-200 px-4 py-2"><p className="text-slate-500">{name}</p><strong className="text-xl">{value ?? '—'}</strong></div>)}
      </div>
      <p className="mb-2">{drive?.reason || '주행 데이터 대기 중'}</p>
      <MapContainer center={center} preferCanvas zoom={20} maxZoom={22} className="h-[58vh] rounded-2xl">
        <View route={route} vehicle={vehicle} follow={follow} setFollow={setFollow}/>
        <TileLayer maxNativeZoom={19} maxZoom={22} url="https://tile.openstreetmap.org/{z}/{x}/{y}.png" attribution="© OpenStreetMap contributors"/>
        {route.length > 1 && <Polyline positions={route}/>}
        {destination && <CircleMarker center={destination} color="#f97316" fillOpacity={1} radius={7}><Tooltip permanent direction="top">목적지</Tooltip></CircleMarker>}
        {returnPoint && <CircleMarker center={returnPoint} color="#0f766e" fillOpacity={1} radius={7}><Tooltip permanent direction="right">복귀지점</Tooltip></CircleMarker>}
        {vehicle && <CircleMarker center={vehicle} color="white" fillColor="#2563eb" fillOpacity={1}><Tooltip permanent direction="left">배송차량</Tooltip><Popup>배송차량 · {gps.map(n=>n.toFixed(2)).join(', ')} m</Popup></CircleMarker>}
      </MapContainer>
    </main>
  </div>
}
