// RenderReflect.cs - version-tolerant access to URP settings and Volume overrides.
//
// URP moves fast: Unity 6.7 adds SSR / GTAO / AgX / Surface Cache GI, and Unity 7 removes the shadow-distance
// properties from the pipeline asset. Everything that is not present in every Unity 6.3+ release is touched by name
// through reflection here, so the project compiles on 6.3 LTS, 6.7 and 7.0 and simply lights up the newer features
// where they exist. Every setter returns false (and does nothing) when the member is missing.
using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
using UnityEngine.Rendering;

namespace DriveChain.Visuals
{
    public static class RenderReflect
    {
        const BindingFlags Inst = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
        static readonly Dictionary<string, Type> typeCache = new Dictionary<string, Type>();

        /// <summary>Finds a type by full name in any loaded assembly (null if this Unity version does not have it).</summary>
        public static Type FindType(string fullName)
        {
            if (typeCache.TryGetValue(fullName, out var t)) return t;
            foreach (var asm in AppDomain.CurrentDomain.GetAssemblies())
            {
                t = asm.GetType(fullName, false);
                if (t != null) break;
            }
            typeCache[fullName] = t;
            return t;
        }

        public const string URP = "UnityEngine.Rendering.Universal.";

        /// <summary>Converts a value to the target type; enums accept a name ("AgX") or an integer.</summary>
        public static bool TryConvert(object v, Type target, out object result)
        {
            result = null;
            try
            {
                if (v == null) { result = null; return !target.IsValueType; }
                if (target.IsInstanceOfType(v)) { result = v; return true; }
                if (target.IsEnum)
                {
                    if (v is string s)
                    {
                        foreach (var n in Enum.GetNames(target))
                            if (string.Equals(n, s, StringComparison.OrdinalIgnoreCase)) { result = Enum.Parse(target, n); return true; }
                        return false;                                   // name not in this Unity version's enum
                    }
                    result = Enum.ToObject(target, Convert.ToInt32(v));
                    return true;
                }
                if (target == typeof(bool) && v is int i) { result = i != 0; return true; }
                result = Convert.ChangeType(v, target, System.Globalization.CultureInfo.InvariantCulture);
                return true;
            }
            catch { return false; }
        }

        static FieldInfo FindField(Type t, string name)
        {
            for (var k = t; k != null; k = k.BaseType)
            {
                var f = k.GetField(name, Inst | BindingFlags.DeclaredOnly);
                if (f != null) return f;
            }
            return null;
        }

        /// <summary>Sets a public property, or failing that a (possibly private) field, on any object.</summary>
        public static bool SetMember(object target, string name, object value)
        {
            if (target == null) return false;
            var t = target.GetType();
            var p = t.GetProperty(name, Inst);
            if (p != null && p.CanWrite && p.GetSetMethod(true) != null && TryConvert(value, p.PropertyType, out var pv))
            {
                try { p.SetValue(target, pv); return true; } catch { }
            }
            var f = FindField(t, name) ?? FindField(t, "m_" + char.ToUpperInvariant(name[0]) + name.Substring(1));
            if (f != null && TryConvert(value, f.FieldType, out var fv)) { f.SetValue(target, fv); return true; }
            return false;
        }

        public static object GetMember(object target, string name)
        {
            if (target == null) return null;
            var t = target.GetType();
            var p = t.GetProperty(name, Inst);
            if (p != null && p.CanRead) { try { return p.GetValue(target); } catch { } }
            var f = FindField(t, name) ?? FindField(t, "m_" + char.ToUpperInvariant(name[0]) + name.Substring(1));
            return f?.GetValue(target);
        }

        // ---------------------------------------------------------------- Volume overrides

        /// <summary>Gets or adds a VolumeComponent by full type name. Null if the type does not exist in this Unity version.</summary>
        public static VolumeComponent GetOrAdd(VolumeProfile profile, string fullTypeName)
        {
            var t = FindType(fullTypeName);
            if (profile == null || t == null || !typeof(VolumeComponent).IsAssignableFrom(t)) return null;
            foreach (var c in profile.components) if (c != null && c.GetType() == t) return c;
            var comp = profile.Add(t, true);
            return comp;
        }

        public static VolumeComponent Get(VolumeProfile profile, string fullTypeName)
        {
            var t = FindType(fullTypeName);
            if (profile == null || t == null) return null;
            foreach (var c in profile.components) if (c != null && c.GetType() == t) return c;
            return null;
        }

        /// <summary>Overrides a VolumeParameter (value + overrideState) found by field name, also trying the m_Name backing field.</summary>
        public static bool SetParam(VolumeComponent comp, string name, object value)
        {
            if (comp == null) return false;
            var t = comp.GetType();
            var f = FindField(t, name) ?? FindField(t, "m_" + char.ToUpperInvariant(name[0]) + name.Substring(1));
            if (f == null || !typeof(VolumeParameter).IsAssignableFrom(f.FieldType)) return false;
            var param = f.GetValue(comp) as VolumeParameter;
            if (param == null) return false;
            var vp = param.GetType().GetProperty("value", BindingFlags.Instance | BindingFlags.Public);
            if (vp == null || !TryConvert(value, vp.PropertyType, out var cv)) return false;
            vp.SetValue(param, cv);
            param.overrideState = true;
            comp.active = true;
            return true;
        }

        /// <summary>Tries each candidate value in order (e.g. "AgX" then "ACES") and returns the one that was accepted.</summary>
        public static object SetParamFirst(VolumeComponent comp, string name, params object[] candidates)
        {
            foreach (var c in candidates) if (SetParam(comp, name, c)) return c;
            return null;
        }
    }
}
