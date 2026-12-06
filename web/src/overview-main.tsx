// SPDX-License-Identifier: GPL-2.0-only
// The overview page's entry (overview.html; the server serves it at /overview): Overview.tsx.
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import './overview.css';
import { Overview } from './Overview';

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <Overview />
  </StrictMode>,
);
