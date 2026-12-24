// Crisp geometric inline SVG icons (zero emojis, zero external icon fonts).

import React from 'react';

interface IconProps {
  size?: number;
}

const base = (size: number) => ({
  width: size,
  height: size,
  viewBox: '0 0 18 18',
  fill: 'none',
  stroke: 'currentColor',
  strokeWidth: 1.75,
  strokeLinecap: 'round' as const,
  strokeLinejoin: 'round' as const,
  'aria-hidden': true as const,
  focusable: 'false' as const,
});

export const IconCursor: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4 3l10 6-4.5 1.2L8 15 4 3z" />
  </svg>
);

export const IconWaypoint: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="9" cy="9" r="3.5" />
    <path d="M9 2v3.5M9 12.5V16M2 9h3.5M12.5 9H16" />
  </svg>
);

export const IconInsert: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M2.5 12.5Q9 5 15.5 12.5" />
    <circle cx="9" cy="7.5" r="2.2" fill="currentColor" stroke="none" />
    <path d="M9 11.5v4M7 13.5h4" />
  </svg>
);

export const IconReverse: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3.5 6.5h11M11.5 3.5l3 3-3 3" />
    <path d="M14.5 11.5h-11M6.5 8.5l-3 3 3 3" />
  </svg>
);

export const IconObstacle: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="9" cy="9" r="6" />
    <path d="M5 13L13 5" />
  </svg>
);

export const IconFlag: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4.5 3v12" />
    <path d="M4.5 3.5h8.5l-2 3 2 3H4.5" />
  </svg>
);

export const IconPlay: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M5 3.5l9 5.5-9 5.5V3.5z" fill="currentColor" stroke="none" />
  </svg>
);

export const IconPause: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <rect x="4.5" y="3.5" width="3" height="11" fill="currentColor" stroke="none" />
    <rect x="10.5" y="3.5" width="3" height="11" fill="currentColor" stroke="none" />
  </svg>
);

export const IconUndo: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M6 5L3 8l3 3" />
    <path d="M3.5 8h7a4 4 0 1 1 0 8H8" />
  </svg>
);

export const IconRedo: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M12 5l3 3-3 3" />
    <path d="M14.5 8h-7a4 4 0 1 0 0 8H10" />
  </svg>
);

export const IconFit: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3 6.5V3h3.5M11.5 3H15v3.5M15 11.5V15h-3.5M6.5 15H3v-3.5" />
  </svg>
);

export const IconStamp: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="9" cy="9" r="5.5" />
    <circle cx="9" cy="9" r="1.5" fill="currentColor" />
    <path d="M9 1.5v2.5M9 14v2.5M1.5 9H4M14 9h2.5" />
  </svg>
);

export const IconSave: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3.5 3.5h9l2 2v9h-11v-11z" />
    <path d="M6 3.5v4h5.5v-4M6 14.5v-4h6v4" />
  </svg>
);

export const IconSun: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="9" cy="9" r="3" />
    <path d="M9 2v2M9 14v2M2 9h2M14 9h2M4.1 4.1l1.4 1.4M12.5 12.5l1.4 1.4M13.9 4.1l-1.4 1.4M5.5 12.5l-1.4 1.4" />
  </svg>
);

export const IconMoon: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M14.5 10.5A5.8 5.8 0 0 1 7.5 3.5a5.8 5.8 0 1 0 7 7z" />
  </svg>
);

export const IconRadio: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="9" cy="12" r="1.5" fill="currentColor" />
    <path d="M5.8 10.2a4.5 4.5 0 0 1 6.4 0M3.5 7.9a7.8 7.8 0 0 1 11 0" />
  </svg>
);

export const IconChevronUp: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4.5 11.5L9 7l4.5 4.5" />
  </svg>
);

export const IconChevronDown: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4.5 6.5L9 11l4.5-4.5" />
  </svg>
);

export const IconTrash: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3.5 5h11M7 5V3.5h4V5M5 5l.7 9.5h6.6L13 5" />
  </svg>
);

export const IconPlus: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M9 3.5v11M3.5 9h11" />
  </svg>
);

export const IconUpload: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M9 12V3.5M5.5 7L9 3.5 12.5 7M3.5 13.5v1h11v-1" />
  </svg>
);

export const IconDownload: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M9 3.5V12M5.5 8.5L9 12l3.5-3.5M3.5 13.5v1h11v-1" />
  </svg>
);

export const IconCopy: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <rect x="6.5" y="6.5" width="8" height="8" rx="1" />
    <path d="M11.5 6.5V4a1 1 0 0 0-1-1H4a1 1 0 0 0-1 1v6.5a1 1 0 0 0 1 1h2.5" />
  </svg>
);

export const IconEdit: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M11.5 3.5l3 3-8.5 8.5H3v-3l8.5-8.5z" />
  </svg>
);

export const IconTag: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <rect x="3" y="3" width="12" height="12" rx="1.5" />
    <rect x="6" y="6" width="2.2" height="2.2" fill="currentColor" stroke="none" />
    <rect x="9.8" y="9.8" width="2.2" height="2.2" fill="currentColor" stroke="none" />
    <rect x="9.8" y="6" width="2.2" height="2.2" fill="currentColor" stroke="none" />
  </svg>
);

export const IconAlert: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M9 3L2.5 14.5h13L9 3z" />
    <path d="M9 7.5v3.2M9 12.7v.3" />
  </svg>
);

export const IconClose: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4.5 4.5l9 9M13.5 4.5l-9 9" />
  </svg>
);

export const IconRefresh: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M14.5 9a5.5 5.5 0 1 1-1.4-3.7" />
    <path d="M14.5 3.5v2.8h-2.8" />
  </svg>
);

export const IconSliders: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3 5h12M3 9h12M3 13h12" />
    <circle cx="6.5" cy="5" r="1.5" fill="currentColor" />
    <circle cx="11.5" cy="9" r="1.5" fill="currentColor" />
    <circle cx="7.5" cy="13" r="1.5" fill="currentColor" />
  </svg>
);

export const IconSearch: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <circle cx="8" cy="8" r="4.8" />
    <path d="M11.6 11.6L15 15" />
  </svg>
);

export const IconGate: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M3 4.5h12M3 13.5h12" />
    <path d="M4.5 9h9M10.5 6.5L13.5 9l-3 2.5" />
  </svg>
);

export const IconZone: React.FC<IconProps> = ({size = 16}) => (
  <svg {...base(size)}>
    <path d="M4.5 4v10M13.5 4v10" />
    <path d="M4.5 9h9" strokeDasharray="2.5 2" />
    <circle cx="4.5" cy="9" r="1.5" fill="currentColor" stroke="none" />
    <circle cx="13.5" cy="9" r="1.5" fill="currentColor" stroke="none" />
  </svg>
);
