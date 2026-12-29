import React from 'react'
import ReactDOM from 'react-dom/client'
import App from './App'
import './styles/index.css'

// The simulator is a WebGL scene. Without WebGL (hardware acceleration off,
// some remote or locked-down browsers) the canvas stays black with no message,
// so say what is missing instead of showing an empty page.
function hasWebGL(): boolean {
  try {
    const canvas = document.createElement('canvas')
    return !!(canvas.getContext('webgl2') || canvas.getContext('webgl'))
  } catch {
    return false
  }
}

function NoWebGL() {
  return (
    <div style={{
      position: 'fixed', inset: 0, display: 'grid', placeItems: 'center',
      background: '#0d1117', color: '#e6edf3', padding: 24, textAlign: 'center',
      fontFamily: '-apple-system, BlinkMacSystemFont, "Segoe UI", Helvetica, Arial, sans-serif',
    }}>
      <div style={{ maxWidth: 520 }}>
        <h1 style={{ fontSize: 22, margin: '0 0 12px' }}>This browser has WebGL turned off</h1>
        <p style={{ color: '#8b949e', lineHeight: 1.6, margin: '0 0 20px' }}>
          The DroneCtrl simulator draws a 3D scene and needs WebGL. Turn on hardware
          acceleration in your browser settings, or open this page in an up to date
          Chrome, Edge, Firefox or Safari.
        </p>
        <a href="https://github.com/KHALEDNOAMAN/DroneCtrl" style={{ color: '#4493f8' }}>
          Read about the project on GitHub
        </a>
      </div>
    </div>
  )
}

ReactDOM.createRoot(document.getElementById('root') as HTMLElement).render(
  <React.StrictMode>
    {hasWebGL() ? <App /> : <NoWebGL />}
  </React.StrictMode>
)
