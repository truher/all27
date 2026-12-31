package org.team100.lib.util;

import java.util.Map;
import java.util.function.Function;

public class SelectableFunction<T, U> implements Function<T, U> {
    private final NamedChooser<Function<T, U>> m_chooser;

    public SelectableFunction(String name, Map<String, Function<T, U>> fns) {
        if (fns.isEmpty())
            throw new IllegalArgumentException();
        m_chooser = new NamedChooser<>(name);
        int i = 0;
        for (Map.Entry<String, Function<T, U>> e : fns.entrySet()) {
            if (i == 0) {
                m_chooser.addDefault(e.getKey(), e.getValue());
            } else {
                m_chooser.add(e.getKey(), e.getValue());
            }
            ++i;
        }
    }

    @Override
    public U apply(T t) {
        return m_chooser.getSelected().apply(t);
    }

    public void close() {
        m_chooser.close();
    }

}
