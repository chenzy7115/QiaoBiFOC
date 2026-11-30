/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef QIAOBI_GET_MERGE_H
#define QIAOBI_GET_MERGE_H

#include <cstdint>

inline void QB_mergeGetNonce(bool response_pending, uint32_t incoming_nonce,
                             uint32_t& merged_nonce) {
  if (!response_pending || merged_nonce == 0) {
    merged_nonce = incoming_nonce;
  }
}

#endif
