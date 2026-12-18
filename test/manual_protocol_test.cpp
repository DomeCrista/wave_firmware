#include "modem_protocol.h"
#include <cassert>
#include <cstdio>
#include <string>
int main() {
    using namespace modem_protocol;
    Lines d;
    unsigned lines = 0;
    for (unsigned char c : std::string("\r\n+CEREG: 2,1\r\nOK\r\n")) {
        if (d.feed(c) == Frame::line) {
            assert(!strcmp(d.line(), lines++ ? "OK" : "+CEREG: 2,1"));
        }
    }
    assert(lines == 2 && !d.partial());
    assert(error("ERROR") && error("+CME ERROR: 10") && error("+CMS ERROR: 500"));
    assert(!error("SOME ERROR TEXT") && !error("OKAY"));
    Lines overflow;
    for (unsigned i = 0; i < 511; ++i) assert(overflow.feed('A') == Frame::none);
    assert(overflow.feed('A') == Frame::invalid);
    assert(overflow.feed('O') == Frame::none);
    assert(overflow.feed('\n') == Frame::none);
    assert(overflow.feed('O') == Frame::none);
    assert(overflow.feed('K') == Frame::none);
    assert(overflow.feed('\n') == Frame::line && !strcmp(overflow.line(), "OK"));
    assert(overflow.feed(0xff) == Frame::invalid);
    bool query = false;
    assert(registration("+CEREG: 2,1,\"A818\",\"1234\",7", query) == 1 && query);
    assert(registration("+CEREG: 5", query) == 5 && !query);
    assert(registration("+CEREG: 1,\"A818\",\"1234\",7", query) == 1 && !query);
    assert(registration("+CEREG: 2,3", query) == 3 && query);
    assert(registration("+CEREG: 2,99", query) == -1);
    assert(registration("+CEREG: 1,A818,0131CA1F,7", query) == 1 && !query);
    assert(registration("+CEREG: 5,0001,0131CA1F,7", query) == 5 && !query);
    assert(registration("+CEREG: 2,1,A818,0131CA1F,7", query) == 1 && query);
    assert(registration("+CEREG: 2,5,0001,0131CA1F,7", query) == 5 && query);
    assert(context("+CGDCONT: 1,\"IP\",\"internet\",\"100.105.62.11\"", 1, "internet"));
    assert(!context("+CGDCONT: 2,\"IP\",\"internet\"", 1, "internet"));
    assert(!context("+CGDCONT: 1,\"IPV6\",\"internet\"", 1, "internet"));
    assert(!context("+CGDCONT: 1,\"IP\",\"internet.evil\"", 1, "internet"));
    assert(!context("+CGDCONT: 1,\"IP\",\"internet", 1, "internet"));
    assert(integer("+NETOPEN: 1", "+NETOPEN:") == 1);
    assert(integer("+NETOPEN: 1garbage", "+NETOPEN:") == -1);
    assert(due(10, 0xfffffff0U) && !due(0xfffffff0U, 10));
    assert(backoff(0) == 15000 && backoff(1) == 15000 && backoff(2) == 15000);
    assert(backoff(3) == 30000 && backoff(4) == 30000);
    assert(backoff(5) == 60000 && backoff(6) == 60000);
    assert(backoff(7) == 120000 && backoff(8) == 120000);
    assert(backoff(9) == 240000 && backoff(10) == 240000);
    assert(backoff(11) == 300000 && backoff(100) == 300000);
    puts("TEST SUPERATI: righe frammentate, errori, buffer pieno, interrogazioni/URC CEREG, PDP esatto, attese progressive, riavvolgimento contatore");
}
