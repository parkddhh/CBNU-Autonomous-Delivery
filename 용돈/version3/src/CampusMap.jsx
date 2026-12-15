import { useEffect } from 'react'
import { MapContainer, TileLayer, CircleMarker, Popup, Polyline, useMap } from 'react-leaflet'
import 'leaflet/dist/leaflet.css'

const campusCenter = [36.6283, 127.4565]
const startPoint = [36.6270, 127.4550]

const locations = [
  {
    name: 'Engineering Building',
    position: [36.6285, 127.4570],
  },
  {
    name: 'Central Library',
    position: [36.6295, 127.4560],
  },
  {
    name: 'Student Union',
    position: [36.6280, 127.4545],
  },
  {
    name: 'University Main Gate',
    position: [36.6258, 127.4570],
  },
]

const routes = {
  'Engineering Building': [
    startPoint,
    [36.6275, 127.4555],
    [36.6280, 127.4560],
    [36.6285, 127.4570],
  ],
  'Central Library': [
    startPoint,
    [36.6280, 127.4550],
    [36.6288, 127.4555],
    [36.6295, 127.4560],
  ],
  'Student Union': [
    startPoint,
    [36.6275, 127.4548],
    [36.6280, 127.4545],
  ],
  'University Main Gate': [
    startPoint,
    [36.6265, 127.4555],
    [36.6260, 127.4560],
    [36.6258, 127.4570],
  ],
}
function AutoZoom({ route }) {
  const map = useMap()

  useEffect(() => {
  const fitRoute = () => {
    map.invalidateSize()

    if (route && route.length > 0) {
      map.fitBounds(route, {
        padding: [30, 30],
        maxZoom: 17,
        animate: false,
      })
    }
  }

  fitRoute()

  window.addEventListener('resize', fitRoute)

  return () => {
    window.removeEventListener('resize', fitRoute)
  }
}, [map, route])

  return null
}
function CampusMap({ destination, deliveryStatus, deliveryProgress = 0 }) {
  const route = routes[destination] || routes['Engineering Building']
  const progress = deliveryStatus === 'Delivery Completed'
    ? 1
    : deliveryStatus === 'Vehicle En Route'
    ? deliveryProgress / 100
    : 0

const position = progress * (route.length - 1)
const index = Math.min(Math.floor(position), route.length - 2)
const fraction = position - index

const vehiclePosition = [
  route[index][0] + (route[index + 1][0] - route[index][0]) * fraction,
  route[index][1] + (route[index + 1][1] - route[index][1]) * fraction,
]
  return (
    <div className="h-[350px] sm:h-[450px] lg:h-[560px] w-full rounded-xl overflow-hidden">
      <MapContainer
        center={campusCenter}
        zoom={16}
        style={{ height: '100%', width: '100%' }}
      >
        <AutoZoom route={route} />
        <TileLayer
          attribution='&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'
          url="https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png"
        />

        <CircleMarker
         center={vehiclePosition}
          radius={10}
          pathOptions={{
            color: '#ffffff',
            fillColor: '#2563eb',
            fillOpacity: 1,
            weight: 3,
          }}
        >
          <Popup>배송 차량</Popup>
        </CircleMarker>

        {locations.map((location) => (
          <CircleMarker
            key={location.name}
            center={location.position}
            radius={destination === location.name ? 12 : 8}
            pathOptions={{
              color: '#ffffff',
              fillColor: destination === location.name
                ? '#f97316'
                : '#16a34a',
              fillOpacity: 1,
              weight: 3,
            }}
          >
            <Popup>
  {{
    'Engineering Building': '공과대학',
    'Central Library': '중앙도서관',
    'Student Union': '학생회관',
    'University Main Gate': '대학 정문'
  }[location.name] || location.name}
</Popup>
          </CircleMarker>
        ))}

        <Polyline
          positions={route}
          pathOptions={{
            color: '#2563eb',
            weight: 5,
            opacity: 0.8,
          }}
        />

      </MapContainer>
    </div>
  )
}

export default CampusMap
