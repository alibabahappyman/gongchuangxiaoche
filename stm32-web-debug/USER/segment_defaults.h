#ifndef SEGMENT_DEFAULTS_H
#define SEGMENT_DEFAULTS_H
/* Exported by the local trajectory editor. Flash this header to freeze parameters. */
#define WEB_SEGMENT_MAX 12U
#define WEB_SEGMENT_DEFAULT_COUNT 3U
/* type, value, speed, acceleration */
#define WEB_SEGMENT_DEFAULTS { {1,100,50,70}, {3,90,0,0}, {7,0,0,0} }
/* No mechanical limit input is identified in the supplied board project. */
#define WEB_HARD_LIMIT_CONFIGURED 0
#endif
