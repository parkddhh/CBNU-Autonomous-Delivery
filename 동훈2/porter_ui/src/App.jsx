import { useState, useEffect } from 'react'
import { Truck, MapPin, Clock, ArrowRight, ShieldCheck, Battery, Gauge, Satellite } from 'lucide-react'
import CampusMap from './CampusMap'
function App() {
  const [destination, setDestination] = useState('Engineering Building')
  const [deliveryStatus, setDeliveryStatus] = useState('Available')
  const isBusy = deliveryStatus === 'Delivery Requested' || deliveryStatus === 'Vehicle En Route'
  const [deliveryProgress, setDeliveryProgress] = useState(0)
  const [isPaused, setIsPaused] = useState(false)
  const [historyFilter, setHistoryFilter] = useState('All')
  const [historySearch, setHistorySearch] = useState('')
  const [deliveryHistory, setDeliveryHistory] = useState(() => {
  const savedHistory = localStorage.getItem('deliveryHistory')
  return savedHistory ? JSON.parse(savedHistory) : []
})
useEffect(() => {
  localStorage.setItem('deliveryHistory', JSON.stringify(deliveryHistory))
}, [deliveryHistory])
const filteredHistory = deliveryHistory.filter(delivery => {
  const matchesFilter =
    historyFilter === 'All' || delivery.status === historyFilter

  const matchesSearch =
    delivery.destination.toLowerCase().includes(historySearch.toLowerCase()) ||
    delivery.id.toLowerCase().includes(historySearch.toLowerCase())

  return matchesFilter && matchesSearch
})
const totalDeliveries = deliveryHistory.length

const completedDeliveries = deliveryHistory.filter(
  delivery => delivery.status === 'Completed'
).length

const cancelledDeliveries = deliveryHistory.filter(
  delivery => delivery.status === 'Cancelled'
).length
const successRate = totalDeliveries > 0
  ? Math.round((completedDeliveries / totalDeliveries) * 100)
  : 0
  const exportDeliveryHistory = () => {
  const rows = [
    ['배송 번호', '목적지', '날짜', '시간', '상태'],
    ...deliveryHistory.map(delivery => [
      delivery.id,
      delivery.destination,
      delivery.date,
      delivery.time,
      delivery.status
    ])
  ]

  const csvContent = rows.map(row =>
    row.map(value =>
      `"${String(value).replace(/"/g, '""')}"`
    ).join(',')
  ).join('\n')

  const blob = new Blob([csvContent], {
    type: 'text/csv;charset=utf-8;'
  })

  const url = URL.createObjectURL(blob)
  const link = document.createElement('a')

  link.href = url
  link.download = 'CBNU_Delivery_History.csv'
  link.click()

  URL.revokeObjectURL(url)
}
  const remainingTime = Math.ceil((100 - deliveryProgress) / 10)
  const elapsedTime = Math.floor(deliveryProgress / 10)
  const batteryLevel = 85
const vehicleSpeed = deliveryStatus === 'Vehicle En Route' && !isPaused ? 2.5 : 0
const gpsStatus = '연결됨'
  useEffect(() => {
  if (deliveryStatus === 'Delivery Requested') {
    setDeliveryProgress(0)
  }

  if (deliveryStatus === 'Vehicle En Route' && !isPaused) {
    const timer = setInterval(() => {
      setDeliveryProgress(prev => Math.min(prev + 1, 100))
    }, 100)

    return () => clearInterval(timer)
  }

  if (deliveryStatus === 'Delivery Completed') {
    setDeliveryProgress(100)
  }
}, [deliveryStatus, isPaused])
  useEffect(() => {
  if (deliveryStatus === 'Delivery Requested') {
    const timer = setTimeout(() => {
      setDeliveryStatus('Vehicle En Route')
    }, 2000)

    return () => clearTimeout(timer)
  }
  if (deliveryStatus === 'Vehicle En Route' && deliveryProgress >= 100) {
  const newDelivery = {
    id: `CBNU-${Date.now()}`,
    destination: destination,
    date: new Date().toLocaleDateString('ko-KR'),
time: new Date().toLocaleTimeString('ko-KR'),
    status: 'Completed'
  }

  setDeliveryHistory(prev => [newDelivery, ...prev])
  setDeliveryStatus('Delivery Completed')
}
}, [deliveryStatus, deliveryProgress, destination])
  const deliveryInfo = {
  'Engineering Building': { distance: 320, time: 2 },
  'Central Library': { distance: 450, time: 3 },
  'Student Union': { distance: 180, time: 1 },
  'University Main Gate': { distance: 600, time: 4 },
}
const selectedDelivery = deliveryInfo[destination]
const remainingDistance = Math.round(selectedDelivery.distance * (1 - deliveryProgress / 100))
  return (
    <div className="min-h-screen bg-slate-50">

       <header className="bg-white border-b border-slate-200 px-6 md:px-10 py-5 flex flex-wrap items-center justify-between gap-4">
  <div className="flex items-center gap-3">
    <div className="bg-rose-700 text-white p-3 rounded-2xl">
      <Truck size={28} />
    </div>
    <div>
      <h1 className="text-2xl font-bold text-slate-900">
        CBNU AUTO
      </h1>
      <p className="text-xs text-slate-500">
        스마트 캠퍼스 자율주행 배송
      </p>
    </div>
  </div>

  <nav className="flex items-center gap-3 md:gap-6 text-sm font-medium">
    <button onClick={() => window.scrollTo(0, 0)} className="bg-rose-50 text-rose-700 px-5 py-2 rounded-full">
      홈
    </button>
    <button onClick={() => document.getElementById("tracking").scrollIntoView()} className="text-slate-600 hover:text-rose-700 transition">
      실시간 배송 추적
    </button>
    <button onClick={() => document.getElementById("stats").scrollIntoView()} className="text-slate-600 hover:text-rose-700 transition">
      관리자
    </button>
  </nav>
</header>

      <main className="max-w-7xl mx-auto p-8">

        <div className="bg-gradient-to-br from-rose-50 to-white border border-rose-100 rounded-3xl p-5 md:p-6 mb-8 flex flex-col md:flex-row items-center justify-between gap-8">

  <div className="flex-1">
    <p className="inline-block bg-rose-100 text-rose-700 px-4 py-2 rounded-full text-sm font-bold mb-5">
      클릭 체험 · 모의 배송
    </p>

    <h2 className="text-2xl md:text-4xl font-bold text-slate-900 leading-tight mb-5">
      더 스마트한 캠퍼스,
      <br />
      <span className="text-rose-700">
        더 편리한 배송
      </span>
    </h2>

    <p className="text-slate-500 leading-relaxed">
      충북대학교 자율주행 배송 서비스로
      새로운 캠퍼스 생활을 경험하세요.
    </p>
  </div>

  <div className="bg-rose-100 rounded-full w-32 h-32 md:w-40 md:h-40 flex items-center justify-center shrink-0">
    <Truck size={75} className="text-rose-700" />
  </div>

</div>

        <div id="tracking" className="grid grid-cols-1 lg:grid-cols-3 gap-6">

          <div className="lg:col-span-2 self-start lg:sticky lg:top-6 bg-white rounded-2xl border border-slate-200 p-6">
            <h2 className="text-xl font-bold mb-4">캠퍼스 지도</h2>
            <CampusMap onSelect={isBusy ? undefined : name => {
    setDestination(name)
    setDeliveryStatus('Available')
    setDeliveryProgress(0)
  }}
  destination={destination}
  deliveryStatus={deliveryStatus}
  deliveryProgress={deliveryProgress}
/>
            <div className="mt-4 flex flex-wrap items-center gap-5 text-sm text-slate-600">

  <div className="flex items-center gap-2">
    <span className="w-3 h-3 rounded-full bg-blue-600"></span>
    배송 차량
  </div>

  <div className="flex items-center gap-2">
    <span className="w-3 h-3 rounded-full bg-orange-500"></span>
    선택된 목적지
  </div>

  <div className="flex items-center gap-2">
    <span className="w-3 h-3 rounded-full bg-green-600"></span>
    이용 가능한 목적지
  </div>

  <div className="flex items-center gap-2">
    <span className="w-6 h-1 rounded-full bg-blue-600"></span>
    배송 경로
  </div>

</div>
          </div>

          <div className="bg-white rounded-2xl border border-slate-200 p-6">

            <div className="flex items-center gap-2 text-green-600 mb-5">
              <ShieldCheck size={20} />
              <span className="text-sm font-bold">
  {{
    'Available': '배송 차량 이용 가능',
    'Delivery Requested': '배송 요청 완료',
    'Vehicle En Route': '배송 중',
    'Delivery Completed': '배송 완료',
    'Delivery Cancelled': '배송 취소'
  }[deliveryStatus] || deliveryStatus}
</span>
            </div>

            <h2 className="text-2xl font-bold mb-5">
              배송 요청
            </h2>

            <label className="text-sm text-slate-500">
              목적지 선택
            </label>

            <select
  value={destination}
  disabled={isBusy}
  onChange={(e) => {
  setDestination(e.target.value)
  setDeliveryStatus('Available')
  setDeliveryProgress(0)
}}
  className="w-full border border-slate-200 rounded-xl p-3 mt-2 mb-6"
>
              <option value="Engineering Building">공과대학</option>
<option value="Central Library">중앙도서관</option>
<option value="Student Union">학생회관</option>
<option value="University Main Gate">대학 정문</option>
            </select>

            <div className="bg-slate-50 rounded-xl p-4 mb-3 flex items-center gap-3">
              <MapPin className="text-rose-700" />
              <div>
                <p className="text-sm text-slate-500">예상 이동 거리</p>
                <p className="font-bold">{selectedDelivery.distance} m</p>
              </div>
            </div>

            <div className="bg-slate-50 rounded-xl p-4 mb-6 flex items-center gap-3">
              <Clock className="text-rose-700" />
              <div>
                <p className="text-sm text-slate-500">예상 소요 시간</p>
                <p className="font-bold">{selectedDelivery.time} {selectedDelivery.time === 1 ? '분' : '분'}</p>
              </div>
            </div>

            <button
            disabled={isBusy}
  onClick={() => setDeliveryStatus('Delivery Requested')}
  className="w-full  bg-rose-700 hover:bg-rose-800 text-white rounded-xl p-4 font-bold flex items-center justify-center gap-2
  disabled:opacity-50 disabled:cursor-not-allowed"
>
              {isBusy ? '배송 진행 중...' : '배송 요청'}
              <ArrowRight size={20} />
            </button>
            {isBusy && (
  <button
    onClick={() => {
  const cancelledDelivery = {
    id: `CBNU-${Date.now()}`,
    destination: destination,
    date: new Date().toLocaleDateString('ko-KR'),
time: new Date().toLocaleTimeString('ko-KR'),
    status: 'Cancelled'
  }

  setDeliveryHistory(prev => [cancelledDelivery, ...prev])
  setDeliveryStatus('Available')
  setDeliveryProgress(0)
  setIsPaused(false)
}}
    className="w-full mt-3 border border-red-300 text-red-600 hover:bg-red-50 rounded-xl p-3 font-bold"
  >
    배송 취소
  </button>
)}
{deliveryStatus === 'Vehicle En Route' && (
  <button
    onClick={() => setIsPaused(prev => !prev)}
    className={`w-full mt-3 rounded-xl p-3 font-bold text-white ${
      isPaused
        ? 'bg-green-600 hover:bg-green-700'
        : 'bg-amber-500 hover:bg-amber-600'
    }`}
  >
    {isPaused ? '배송 재개' : '일시 정지'}
  </button>
)}
<div className="mt-6 border border-slate-200 rounded-xl p-4">
  <div className="flex items-center justify-between mb-4">
    <h3 className="font-bold text-slate-800">
      차량 정보
    </h3>
    <span className="text-green-600 text-sm font-semibold">
      ● 온라인
    </span>
  </div>

  <div className="grid grid-cols-2 gap-3">
    <div className="bg-slate-50 rounded-xl p-3">
      <Battery className="text-green-600 mb-2" size={24} />
      <p className="text-xs text-slate-500">배터리 잔량</p>
      <p className="text-lg font-bold">{batteryLevel}%</p>
    </div>

    <div className="bg-slate-50 rounded-xl p-3">
      <Gauge className="text-rose-700 mb-2" size={24} />
      <p className="text-xs text-slate-500">차량 속도</p>
      <p className="text-lg font-bold">{vehicleSpeed} m/s</p>
    </div>

    <div className="bg-slate-50 rounded-xl p-3">
      <Satellite className="text-green-600 mb-2" size={24} />
      <p className="text-xs text-slate-500">GPS 신호</p>
      <p className="font-bold">{gpsStatus}</p>
    </div>

    <div className="bg-slate-50 rounded-xl p-3">
      <Truck className="text-rose-700 mb-2" size={24} />
      <p className="text-xs text-slate-500">주행 모드</p>
      <p className="font-bold">자율주행</p>
    </div>
  </div>

  <div className="mt-3 bg-rose-50 rounded-xl p-3 flex items-center gap-3">
  <MapPin className="text-rose-700" size={24} />
  <div>
    <p className="text-xs text-slate-500">
      남은 거리
    </p>
    <p className="text-lg font-bold text-rose-700">
      {remainingDistance} m
    </p>
  </div>
</div>

<div className="mt-3 bg-slate-50 rounded-xl p-3 flex items-center gap-3">
  <Clock className="text-blue-600" size={24} />
  <div>
    <p className="text-xs text-slate-500">
      경과 시간
    </p>
    <p className="text-lg font-bold text-slate-800">
      {elapsedTime} 초
    </p>
  </div>
</div>

<p className="text-xs text-slate-400 mt-3">
  시뮬레이션 차량 상태 정보
</p>
</div>
{deliveryStatus !== 'Available' && (
  <div className="mt-5 border border-slate-200 rounded-xl p-4">
    <h3 className="font-bold text-slate-800 mb-4">
      배송 진행 단계
    </h3>

    {[
      'Delivery Requested',
      'Vehicle En Route',
      'Delivery Completed'
    ].map((stage, index, stages) => {
      const currentStage = stages.indexOf(deliveryStatus)

      return (
        <div key={stage} className="flex items-center gap-3 mb-4">
          <div className={`w-8 h-8 rounded-full flex items-center justify-center text-sm font-bold ${
            index < currentStage || deliveryStatus === 'Delivery Completed'
              ? 'bg-green-500 text-white'
              : index === currentStage
              ? 'bg-rose-700 text-white'
              : 'bg-slate-200 text-slate-500'
          }`}>
            {index < currentStage || deliveryStatus === 'Delivery Completed'
              ? '✓'
              : index + 1}
          </div>

          <span className={`text-sm font-medium ${
            index <= currentStage
              ? 'text-slate-800'
              : 'text-slate-400'
          }`}>
            {{
  'Delivery Requested': '배송 요청 완료',
  'Vehicle En Route': '배송 중',
  'Delivery Completed': '배송 완료'
}[stage] || stage}
          </span>
        </div>
      )
    })}
  </div>
)}
{deliveryStatus !== 'Available' && (
  <div className="mt-5">
    <div className="flex justify-between text-sm font-medium mb-2">
      <span>배송 진행률</span>
      <span>{deliveryProgress}%</span>
    </div>

    <div className="w-full bg-slate-200 rounded-full h-3 overflow-hidden">
      <div
        className="bg-rose-700 h-full rounded-full transition-all duration-100"
        style={{ width: `${deliveryProgress}%` }}
      />
    </div>
    {deliveryStatus === 'Vehicle En Route' && (
  <p className="text-sm text-slate-500 mt-2">
    {remainingTime}초 후 도착 예정
  </p>
)}
  </div>
)}
{deliveryStatus === 'Delivery Completed' && (
  <div className="mt-4 bg-green-50 border border-green-200 rounded-xl p-4">
    <div className="flex items-center gap-2 text-green-700 font-bold">
      <ShieldCheck size={22} />
      배송 완료!
    </div>
    <p className="text-sm text-green-600 mt-2">
      배송 물품이 {{
  'Engineering Building': '공과대학',
  'Central Library': '중앙도서관',
  'Student Union': '학생회관',
  'University Main Gate': '대학 정문'
}[destination] || destination}에 도착했습니다.
    </p>
  </div>
)}
          </div>
        </div>
        <div id="stats" className="mt-8 bg-white rounded-2xl border border-slate-200 p-6">
  <h2 className="text-xl font-bold mb-5">
    배송 통계
  </h2>

  <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-4">

    <div className="bg-rose-50 rounded-xl p-5">
      <p className="text-sm text-slate-600">
        전체 배송 건수
      </p>
      <p className="text-3xl font-bold text-rose-700 mt-2">
        {totalDeliveries}
      </p>
    </div>

    <div className="bg-green-50 rounded-xl p-5">
      <p className="text-sm text-slate-600">
        완료된 배송
      </p>
      <p className="text-3xl font-bold text-green-600 mt-2">
        {completedDeliveries}
      </p>
    </div>

    <div className="bg-red-50 rounded-xl p-5">
      <p className="text-sm text-slate-600">
        취소된 배송
      </p>
      <p className="text-3xl font-bold text-red-600 mt-2">
        {cancelledDeliveries}
      </p>
    </div>
<div className="bg-purple-50 rounded-xl p-5">
  <p className="text-sm text-slate-600">
    배송 성공률
  </p>
  <p className="text-3xl font-bold text-purple-600 mt-2">
    {successRate}%
  </p>
</div>
  </div>
</div>
<div className="mt-8 bg-white rounded-2xl border border-slate-200 p-6">
  <div className="flex flex-wrap items-center justify-between gap-3 mb-5">
    <h2 className="text-xl font-bold">
      배송 내역
    </h2>
    <input
  type="text"
  placeholder="배송 내역 검색..."
  value={historySearch}
  onChange={(e) => setHistorySearch(e.target.value)}
  className="w-full sm:w-auto border border-slate-200 rounded-lg px-3 py-2 text-sm"
/>
    <select
  value={historyFilter}
  onChange={(e) => setHistoryFilter(e.target.value)}
  className="border border-slate-200 rounded-lg px-3 py-2 text-sm"
>
  <option value="All">전체 배송</option>
<option value="Completed">완료</option>
<option value="Cancelled">취소</option>
</select>
    <div className="flex flex-wrap items-center gap-3">
  <span className="text-sm text-slate-500">
    전체 {deliveryHistory.length}건 중 {filteredHistory.length}건
  </span>
<button
  disabled={deliveryHistory.length === 0}
  onClick={exportDeliveryHistory}
  className="text-sm font-semibold text-rose-700 border border-rose-200 rounded-lg px-3 py-2 hover:bg-rose-50 disabled:opacity-50 disabled:cursor-not-allowed"
>
  CSV 내보내기
</button>
  <button
    disabled={deliveryHistory.length === 0 || isBusy}
    onClick={() => {
      if (window.confirm('모든 배송 내역을 삭제하시겠습니까?')) {
        setDeliveryHistory([])
      }
    }}
    className="text-sm font-semibold text-red-600 border border-red-200 rounded-lg px-3 py-2 hover:bg-red-50 disabled:opacity-50 disabled:cursor-not-allowed"
  >
    배송 내역 삭제
  </button>
</div>
  </div>

  {filteredHistory.length === 0 ? (
    <p className="text-slate-400 text-center py-8">
      검색 조건에 맞는 배송 내역이 없습니다.
    </p>
  ) : (
    <div className="space-y-3">
      {filteredHistory.map((delivery) => (
        <div
          key={delivery.id}
          className="border border-slate-200 rounded-xl p-4"
        >
          <div className="flex justify-between items-center">
            <p className="font-bold text-slate-800">
              {delivery.id}
            </p>
            <span className={`text-sm font-bold ${
  delivery.status === 'Completed'
    ? 'text-green-600'
    : 'text-red-600'
}`}>
  {{
  'Completed': '완료',
  'Cancelled': '취소'
}[delivery.status] || delivery.status}
</span>
          </div>

          <p className="text-slate-700 mt-2">
            {{
  'Engineering Building': '공과대학',
  'Central Library': '중앙도서관',
  'Student Union': '학생회관',
  'University Main Gate': '대학 정문'
}[delivery.destination] || delivery.destination}
          </p>

          <p className="text-xs text-slate-400 mt-2">
            {delivery.date} | {delivery.time}
          </p>
        </div>
      ))}
    </div>
  )}
</div>
        <footer className="text-center text-sm text-slate-400 mt-10">
          CBNU AUTO | Autonomous Delivery Project
        </footer>

      </main>
    </div>
  )
}

export default App
