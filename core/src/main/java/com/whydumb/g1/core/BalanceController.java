package com.whydumb.g1.core;

/** 매 물리 스텝(2ms)마다 관절 토크를 정한다. */
public interface BalanceController {
    String name();

    void reset();

    /** step은 0부터 세는 물리 스텝 번호. 반환값은 관절 순서의 토크(Nm). */
    double[] torques(G1Physics p, long step);
}
