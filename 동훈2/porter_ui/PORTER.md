# CBNU AUTO · Porter2
Source [용돈/version3](https://github.com/parkddhh/CBNU-Autonomous-Delivery/tree/dffa7d6be7cbbb5207005d0f940f3c06756a29df/용돈/version3).

Start the Porter2 map service, the 20 km/h LiDAR preview and the crossing scenarios as usual.
Open the loopback URL printed by the local UI server. Choose a saved destination, then press
**출발**. The map service checks the stopped vehicle and builds its usual route. The UI
starts the existing Drive launcher if needed. **복귀** sends the same request as the map's
return button. Leave MORAI in AV ExternalCtrl / D.

To run the local UI server from a terminal with ROS set up, use
`/usr/bin/python3 porter_ui/server.py --map-dir map_data/chungbuk_uni`.
The GitHub demo uses mock data. Destination and vehicle controls are available on the
simulator laptop at the local live URL.
The demo at / uses mock data and browser storage only. Map tiles require internet.
To rebuild use `npm ci && npm run build`. To preview the demo without ROS use
`python3 -m http.server 5178 --bind 127.0.0.1 --directory dist`.
