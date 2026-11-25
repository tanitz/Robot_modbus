// pages/strings.pages.js - FROZEN (integrator). Merges the two owners' tables;
// B1 edits strings.b1.js, B2 edits strings.b2.js.
import { stringsB1 } from './strings.b1.js';
import { stringsB2 } from './strings.b2.js';
import { stringsTeach } from './strings.teach.js';

export const pageStrings = { ...stringsB1, ...stringsB2, ...stringsTeach };
