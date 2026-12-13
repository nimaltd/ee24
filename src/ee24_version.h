/**
 * @file        ee24_version.h
 * @brief       The version of ee24, written by libNIMA from libnima.yml.
 *
 * Change version: in libnima.yml, not this file. libNIMA writes it again on every
 * install, and its editor whenever it saves libnima.yml.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef EE24_VERSION_H
#define EE24_VERSION_H

#define EE24_VERSION_MAJOR      4
#define EE24_VERSION_MINOR      0
#define EE24_VERSION_PATCH      0

/** The version as one number, for #if EE24_VERSION >= EE24_VERSION_OF(1, 2, 0). */
#define EE24_VERSION_OF(major, minor, patch)  ((major) * 65536UL + (minor) * 256UL + (patch))
#define EE24_VERSION            EE24_VERSION_OF(EE24_VERSION_MAJOR, EE24_VERSION_MINOR, EE24_VERSION_PATCH)

/** The version as text, such as "1.2.0", made from the three numbers. */
#define EE24_VERSION_STRING     EE24_VERSION_TEXT(EE24_VERSION_MAJOR) "." \
                                EE24_VERSION_TEXT(EE24_VERSION_MINOR) "." \
                                EE24_VERSION_TEXT(EE24_VERSION_PATCH)
#define EE24_VERSION_TEXT(x)    EE24_VERSION_TEXT_(x)
#define EE24_VERSION_TEXT_(x)   #x

#endif /* EE24_VERSION_H */
