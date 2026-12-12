/*******************************************************************************
 *
 * File        : MiniJson.java (v1.0)
 * Library     : LyonLib (RBL) - FIRST edition (pure Java 8, no FTC SDK dependency)
 * Description : Minimal JSON reader (objects -> Map, arrays -> List, numbers -> Double, strings,
 *               true/false/null). Enough for PathPlanner .auto files; no Android dependency.
 *
 * Authors     : Robo'Lyon (AKA), 2026
 * Organization: Robo'Lyon - FRC Team 5553
 *               Lycée Notre-Dame-de-Bellegarde, France
 * Github      : https://github.com/Team5553-RoboLyon
 *
 *******************************************************************************/
package org.firstinspires.ftc.LyonLib.FIRST.utils;

import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Recursive-descent JSON parser, written to read PathPlanner {@code .auto} files without pulling a JSON library
 * (org.json behaves differently on Android and on a PC JVM, and is absent from plain Java tests).
 *
 * <p>Grammar: value = object | array | string | number | true | false | null. Objects keep the key order
 * (LinkedHashMap). Numbers are always returned as Double. A syntax error throws IOException with the character
 * position. Not a validating parser: it is only meant for trusted, tool-generated files. Tested on PC.</p>
 */
public final class MiniJson
{
    private final String s;
    private int i;

    private MiniJson(String s) { this.s = s; }

    public static Object parse(String text) throws IOException
    {
        MiniJson p = new MiniJson(text);
        p.ws();
        Object v = p.value();
        p.ws();
        if (p.i != p.s.length()) throw p.err("contenu apres la fin du JSON");
        return v;
    }

    private IOException err(String m) { return new IOException("JSON invalide (caractere " + i + ") : " + m); }

    private void ws() { while (i < s.length() && Character.isWhitespace(s.charAt(i))) i++; }

    private Object value() throws IOException
    {
        if (i >= s.length()) throw err("fin inattendue");
        char c = s.charAt(i);
        switch (c)
        {
            case '{': return object();
            case '[': return array();
            case '"': return string();
            case 't': word("true"); return Boolean.TRUE;
            case 'f': word("false"); return Boolean.FALSE;
            case 'n': word("null"); return null;
            default: return number();
        }
    }

    private void word(String w) throws IOException
    {
        if (!s.startsWith(w, i)) throw err("mot inconnu");
        i += w.length();
    }

    private Map<String, Object> object() throws IOException
    {
        Map<String, Object> m = new LinkedHashMap<>();
        i++; ws();
        if (i < s.length() && s.charAt(i) == '}') { i++; return m; }
        while (true)
        {
            ws();
            if (i >= s.length() || s.charAt(i) != '"') throw err("cle attendue");
            String k = string();
            ws();
            if (i >= s.length() || s.charAt(i) != ':') throw err("':' attendu");
            i++; ws();
            m.put(k, value());
            ws();
            if (i >= s.length()) throw err("'}' attendu");
            char c = s.charAt(i++);
            if (c == '}') return m;
            if (c != ',') throw err("',' ou '}' attendu");
        }
    }

    private List<Object> array() throws IOException
    {
        List<Object> l = new ArrayList<>();
        i++; ws();
        if (i < s.length() && s.charAt(i) == ']') { i++; return l; }
        while (true)
        {
            ws();
            l.add(value());
            ws();
            if (i >= s.length()) throw err("']' attendu");
            char c = s.charAt(i++);
            if (c == ']') return l;
            if (c != ',') throw err("',' ou ']' attendu");
        }
    }

    private String string() throws IOException
    {
        StringBuilder b = new StringBuilder();
        i++;
        while (i < s.length())
        {
            char c = s.charAt(i++);
            if (c == '"') return b.toString();
            if (c == '\\')
            {
                if (i >= s.length()) break;
                char e = s.charAt(i++);
                switch (e)
                {
                    case 'n': b.append('\n'); break;
                    case 't': b.append('\t'); break;
                    case 'r': b.append('\r'); break;
                    case 'b': b.append('\b'); break;
                    case 'f': b.append('\f'); break;
                    case 'u':
                        if (i + 4 > s.length()) throw err("\\u incomplet");
                        b.append((char) Integer.parseInt(s.substring(i, i + 4), 16)); i += 4; break;
                    default: b.append(e);
                }
            }
            else b.append(c);
        }
        throw err("chaine non terminee");
    }

    private Double number() throws IOException
    {
        int a = i;
        while (i < s.length() && "+-0123456789.eE".indexOf(s.charAt(i)) >= 0) i++;
        if (a == i) throw err("valeur attendue");
        try { return Double.parseDouble(s.substring(a, i)); }
        catch (NumberFormatException e) { throw err("nombre illisible"); }
    }
}
