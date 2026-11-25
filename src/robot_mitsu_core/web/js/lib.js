// lib.js - OWNER: architect (frozen). The ONE place that imports the vendored
// Preact + htm bundle. Every other module imports from here:
//     import { html, useState, useEffect } from '../lib.js';
// so that there is exactly one Preact instance in the page.
export {
  h, html, render, Component, createContext,
  useState, useReducer, useEffect, useLayoutEffect, useRef, useImperativeHandle,
  useMemo, useCallback, useContext, useDebugValue, useErrorBoundary,
} from '../vendor/preact/htm-preact-standalone.module.js';
