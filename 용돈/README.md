
# 🚚 CBNU AUTO

충북대학교 캠퍼스 자율주행 배송 서비스

## 📌 프로젝트 소개

충북대학교 캠퍼스 내 자율주행 배송 서비스를 위한 웹사이트 개발 프로젝트입니다.

사용자가 배송 목적지를 선택하고 차량의 위치, 배송 진행 상황 및 차량 상태를 실시간 시뮬레이션으로 확인할 수 있는 시스템입니다.

## 🌐 웹사이트 버전

| 버전 | 디자인 유형 | 웹사이트 |
|---|---|---|
| Version 1 | 기본형 네이비 디자인 | [웹사이트 바로가기](https://cbnu-auto-delivery-v1.netlify.app) |
| Version 2 | 관제 시스템 대시보드 디자인 | [웹사이트 바로가기](https://cbnu-auto-delivery-v2.netlify.app) |
| Version 3 | 스마트 캠퍼스 디자인 | [웹사이트 바로가기](https://cbnu-auto-delivery-v3.netlify.app) |

## ⚙️ 주요 기능

- 캠퍼스 지도 및 배송 경로 표시
- 배송 목적지 선택
- 자율주행 차량 이동 시뮬레이션
- 배송 요청 및 취소
- 배송 진행률 및 예상 도착 시간 표시
- 차량 배터리, 속도 및 GPS 상태 표시
- 배송 통계 및 배송 기록 관리
- 배송 기록 검색 및 필터링
- CSV 파일 내보내기
- PC 및 모바일 반응형 디자인
- 한국어 사용자 인터페이스

## 🛠️ 사용 기술

- React
- Vite
- JavaScript
- Tailwind CSS
- React Leaflet
- OpenStreetMap
- Lucide React
- Netlify
- GitHub

## 📂 프로젝트 구조

```text
용돈/
├── version1/
├── version2/
├── version3/
└── README.md
```

## 💻 실행 방법

1. 실행할 버전의 폴더를 VS Code에서 엽니다.

2. 필요한 패키지를 설치합니다.

```bash
npm install
```

3. 개발 서버를 실행합니다.

```bash
npm run dev
```

4. 브라우저에서 아래 주소로 접속합니다.

```text
http://localhost:5173
```

## 📦 프로젝트 빌드

```bash
npm run build
```

## 📝 참고 사항

현재 웹사이트는 자율주행 배송 서비스의 시뮬레이션 및 사용자 인터페이스 구현을 목적으로 개발되었습니다.

실제 자율주행 차량과의 연동은 향후 개발 단계에서 진행할 수 있습니다.

---

충북대학교 자율주행 배송 서비스 개발 프로젝트
