import { createRoot } from 'react-dom/client'
import '@fontsource-variable/saira/index.css'
import '@fontsource-variable/noto-sans-sinhala/index.css'
import '@fontsource-variable/noto-sans-tamil/index.css'
import './app.css'
import { App } from './App'
createRoot(document.getElementById('root')!).render(<App />)
