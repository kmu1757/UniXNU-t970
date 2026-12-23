"""What the 27.3.1 user space asks of en0 that 18.7 does not, as edits of drivers/PongWifi/PongWifiNet.cpp.

Applied after NET_EDITS and REJOIN_EDITS of build-t970-ath11k-link.py (build.py, wifi_27). Sizes and offsets were read from
IO80211 of 27.3.1 and compared with 18.7.10. Checked by ../test_wifi_abi.py.
"""

WIFI27_EDITS = (
    ('extern "C" void pong_wifi_wake(void);',
     'extern "C" bool pong_user_is_27(void);   // xnu27, kern_exec.c\nextern "C" void pong_wifi_wake(void);'),
    # ASSOCIATE is 0x290 bytes instead of 0x384. All the driver reads (up to the key's end, 0x8c) is where 18.7 has it;
    # what moved is behind 0x1fc. copy_in() zeroes what the shorter request does not have.
    ('      const bool darwin24=rq.req_len==sizeof(assoc_request24);\n',
     '      static_assert(__builtin_offsetof(assoc_request24,rest)<=0x290,"27 association ABI");\n'
     '      const bool darwin24=rq.req_len==sizeof(assoc_request24) || rq.req_len==0x290;\n'),
    # CARD_CAPABILITIES is 23 bytes instead of 19. What the four new ones mean is not known: they stay zero.
    ('rq.req_len>19?19:rq.req_len', 'rq.req_len>23?23:rq.req_len'),
    # 27 reads 0x21c bytes behind the interface name of "association done" without looking at the event's length. The word
    # at 0x218 says whether the result (at 0x214) is in there; zero makes it ask for ASSOCIATE_RESULT, as 18.7 does for
    # an event without data. The zeros are a vector of their own: `data` above holds 128 bytes.
    ('msg.dv[0].data_length = static_cast<uint32_t>(16 + length); msg.dv[0].data_ptr = data;\n',
     'msg.dv[0].data_length = static_cast<uint32_t>(16 + length); msg.dv[0].data_ptr = data;\n'
     '  static const uint8_t noResult27[0x21c] = {};\n'
     '  if (code == kEvAssocDone && !length && pong_user_is_27()) {\n'
     '    msg.dv[1].data_length = sizeof noResult27; msg.dv[1].data_ptr = const_cast<uint8_t *>(noResult27);\n'
     '  }\n'),
)
